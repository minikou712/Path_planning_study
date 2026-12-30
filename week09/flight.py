"""WPML 直线到点停任务的运动、拍照、地形净空及提前返航情景。"""

from dataclasses import dataclass
from math import atan2, degrees, hypot, isfinite, sqrt

import numpy as np

from week03.cpp.pv_cpp import segment_intersects_polygon
from week07.navigation import GEOD, validate_lonlat, wgs84_to_utm


@dataclass(frozen=True)
class Model:
    clearance_m: float = 25.
    rth_m: float = 120.
    climb_mps: float = 2.
    descent_mps: float = 1.5
    accel_mps2: float = 2.
    yaw_dps: float = 45.
    pitch_dps: float = 30.
    settle_s: float = .5
    photo_s: float = 1.
    battery_wh: float = 77.
    hover_min: float = 40.
    mass_kg: float = .895
    climb_efficiency: float = .7

    def __post_init__(self):
        if any(not isfinite(v) or v <= 0 for v in vars(self).values()) or self.climb_efficiency > 1:
            raise ValueError('无效的预演参数')

    def energy(self, seconds, climb):
        # 以手册无风悬停时长估计时间成本，再加爬升势能。下降不计能量回收。
        hover = self.battery_wh * seconds / (60 * self.hover_min)
        return hover + self.mass_kg * 9.80665 * climb / (3600 * self.climb_efficiency)


def delta(angle):
    return (angle + 180.) % 360. - 180.


def motion(length, dz, speed, yaw_change, model):
    """直线段首尾速度均为零。返回运动总时长和加速段时长，偏航在运动期间完成。"""
    if not isfinite(speed) or speed <= 0 or length <= 0:
        raise ValueError('航段长度及速度须为正')
    vertical_limit = model.climb_mps if dz >= 0 else model.descent_mps
    peak = min(speed, sqrt(length * model.accel_mps2))
    if dz:
        peak = min(peak, vertical_limit * length / abs(dz))
    ramp = peak / model.accel_mps2
    time = length / peak + ramp
    # 偏航受限时将整段速度曲线同比放慢，保持距离不变。
    factor = max(1., abs(delta(yaw_change)) / (model.yaw_dps * time))
    return time * factor, ramp * factor


def zone_rings(geojson, grid):
    """WGS84 禁飞区按全高度封闭多边形处理，接触边界也记入。"""
    if geojson is None:
        return None
    if geojson.get('type') != 'FeatureCollection' or not geojson.get('features'):
        raise ValueError('需要非空的 WGS84 GeoJSON FeatureCollection')
    rings = []
    for feature in geojson['features']:
        geometry = feature['geometry']
        if geometry['type'] not in ('Polygon', 'MultiPolygon'):
            raise ValueError('禁飞区只支持 Polygon 或 MultiPolygon')
        shapes = geometry['coordinates']
        if geometry['type'] == 'Polygon':
            shapes = [shapes]
        if not shapes:
            raise ValueError('禁飞区多边形不能为空')
        for shape in shapes:
            if len(shape) != 1 or len(shape[0]) < 4 or shape[0][0] != shape[0][-1]:
                raise ValueError('需要无内洞的闭合多边形')
            ring = grid.pixels(validate_lonlat(shape[0][:-1]))
            rings.append([tuple(p) for p in ring.tolist()])
    return rings


def zone_status(a, b, rings):
    if rings is None:
        return 'unchecked'
    return 'intersects' if any(segment_intersects_polygon(a, b, r) for r in rings) else 'clear'


def direct_return(grid, position, home, distance, model):
    """手册直线返航的水平段假设。5 m 内原地降落，50 m 内保持高度，否则先升到设定值。"""
    if distance <= 5.:
        return None, None
    altitude = position[2] if distance <= 50. else max(position[2], home[2] + model.rth_m)
    check = grid.segment((*position[:2], altitude), (*home[:2], altitude))
    return altitude, check


def _optional(value, digits=4):
    return None if value is None else round(float(value), digits)


def _obstacle_status(obstacles, hits):
    if obstacles is None:
        return 'unchecked'
    return 'conflict' if hits else 'no_hit'


def rehearse(segment, grid, speed, model, *, actions=True, rings=None, obstacles=None):
    """传入逐字段比对过 WPML 的闭环，输出汇总、逐段记录与离线播放器数据。"""
    points = segment.points
    if points[0].position != points[-1].position:
        raise ValueError('预演需要闭环任务')
    lonlat = np.array([(p.lon, p.lat) for p in points])
    pixels = grid.pixels(lonlat).tolist()
    _, xy = wgs84_to_utm(lonlat)
    # 临近 5／50 m 分界时，投影尺度差异会改变返航分支，距离按 WGS84 测地线判断。
    home_points = np.broadcast_to(lonlat[0], lonlat.shape)
    _, _, home_distances = GEOD.inv(*lonlat.T, *home_points.T)
    heights = segment.heights
    home = (*pixels[0], segment.origin)
    surface = [grid.elevation(*pixel) for pixel in pixels]
    if surface[0] is None or abs(surface[0] - segment.origin) > .001:
        raise ValueError('模拟起飞点与原始地表不一致')
    flight = [(*pixel, segment.origin + h) for pixel, h in zip(pixels, heights)]
    vertical_hits = set()
    if obstacles is not None:
        positions = obstacles.coordinates(points)
        ground_home = (*positions[0][:2], segment.origin)
        vertical_hits = obstacles.hits(ground_home, positions[0])
    if heights[0] <= 0:
        raise ValueError('起点须在地表上方')
    takeoff, up_ramp = motion(heights[0], heights[0], model.climb_mps, 0., model)
    landing, down_ramp = motion(heights[-1], -heights[-1], model.descent_mps, 0., model)
    turn_index = segment.last - segment.first if segment.retrace else len(points) - 1
    elapsed, climb, distance = takeoff, heights[0], heights[0]
    pitch, previous_course, max_turn = 0., None, 0.
    minimum, shortcut = None, None
    rows, frames = [], []
    captures = 0
    for i, point in enumerate(points):
        arrival = elapsed
        rotate = abs(point.pitch - pitch) / model.pitch_dps if actions else 0.
        shoot = actions and point.photo
        captures += int(shoot)
        elapsed += rotate + model.settle_s + model.photo_s * shoot
        pitch = point.pitch if actions else 0.
        frame = [round(pixels[i][0], 8), round(pixels[i][1], 8), heights[i], point.yaw,
                 pitch if actions else None, int(shoot), round(arrival, 5), round(elapsed, 5)]
        frames.append(frame)
        if i == len(points) - 1:
            frame.append(0.)
            break
        nxt = points[i + 1]
        dx, dy = xy[i + 1] - xy[i]
        dz = heights[i + 1] - heights[i]
        length = hypot(dx, dy, dz)
        course = degrees(atan2(dx, dy)) if dx or dy else previous_course
        turn = abs(delta(course - previous_course)) if previous_course is not None and course is not None else 0.
        max_turn = max(max_turn, turn)
        previous_course = course
        duration, ramp = motion(length, dz, speed, nxt.yaw - point.yaw, model)
        frame.append(round(ramp, 5))
        distance += length
        climb += max(0., dz)
        check = grid.segment(flight[i], flight[i + 1])
        if check.minimum_m is not None and (minimum is None or check.minimum_m < minimum[0]):
            minimum = (check.minimum_m, i, check.t)
        # 每个出发航点都做一次独立直线返航检查，包含原路返程上的航点。
        home_distance = float(home_distances[i])
        direct_h, direct = direct_return(grid, flight[i], home, home_distance, model)
        hits, direct_hits = set(), set()
        if obstacles is not None:
            hits = obstacles.hits(positions[i], positions[i+1])
            direct_hits = obstacles.return_hits(positions[i], ground_home, direct_h, surface[i])
        if direct and direct.minimum_m is not None and (shortcut is None or direct.minimum_m < shortcut[0]):
            shortcut = (direct.minimum_m, i, direct.t, direct_h - segment.origin)
        rows.append(dict(start=i, end=i + 1, source_index=point.index,
                         phase='return' if i >= turn_index else 'outbound',
                         longitude=point.lon, latitude=point.lat, relative_m=heights[i],
                         yaw_deg=point.yaw, pitch_deg=point.pitch if actions else None, photo=int(shoot),
                         arrival_s=round(arrival, 4), departure_s=round(elapsed, 4),
                         next_arrival_s=round(elapsed + duration, 4), distance_m=round(length, 4),
                         turn_deg=round(turn, 3), yaw_change_deg=round(delta(nxt.yaw - point.yaw), 4),
                         status=check.status(model.clearance_m), minimum_m=_optional(check.minimum_m),
                         minimum_t=_optional(check.t, 8), missing=check.missing,
                         zone=zone_status(pixels[i], pixels[i + 1], rings),
                         obstacle_ids='|'.join(sorted(hits)),
                         obstacle_status=_obstacle_status(obstacles, hits),
                         home_distance_m=round(home_distance, 3),
                         direct_height_m=_optional(direct_h - segment.origin) if direct else None,
                         direct_status=direct.status(model.clearance_m) if direct else 'local_landing',
                         direct_min_m=_optional(direct.minimum_m) if direct else None,
                         direct_t=_optional(direct.t, 8) if direct else None,
                         direct_obstacle_ids='|'.join(sorted(direct_hits)),
                         direct_obstacle_status=_obstacle_status(obstacles, direct_hits),
                         direct_zone=zone_status(pixels[i], pixels[0] if direct else pixels[i], rings)))
        elapsed += duration

    elapsed += landing
    distance += heights[-1]
    wh = model.energy(elapsed, climb)
    summary = dict(points=len(points), legs=len(rows), photos=captures, home_m=segment.origin,
                   distance_m=round(distance, 2), climb_m=round(climb, 2), duration_s=round(elapsed, 3),
                   energy_wh=round(wh, 4), battery_pct=round(100 * wh / model.battery_wh, 3),
                   takeoff_s=round(takeoff, 3), landing_s=round(landing, 3),
                   max_turn_deg=round(max_turn, 3), turn_90_count=sum(r['turn_deg'] >= 90 for r in rows),
                   minimum_m=_optional(minimum[0]) if minimum else None,
                   below=sum(r['status'] == 'below' for r in rows),
                   unknown=sum(r['status'] == 'unknown' for r in rows),
                   direct_min_m=_optional(shortcut[0]) if shortcut else None,
                   direct_index=shortcut[1] if shortcut else None,
                   direct_below=sum(r['direct_status'] == 'below' for r in rows),
                   direct_unknown=sum(r['direct_status'] == 'unknown' for r in rows),
                   local_landing=sum(r['direct_status'] == 'local_landing' for r in rows),
                   vertical_obstacle_ids='|'.join(sorted(vertical_hits)),
                   vertical_obstacle_status=_obstacle_status(obstacles, vertical_hits),
                   obstacle_hits=sum(bool(r['obstacle_ids']) for r in rows) if obstacles else None,
                   direct_obstacle_hits=sum(bool(r['direct_obstacle_ids']) for r in rows) if obstacles else None,
                   zone_hits=sum(r['zone'] == 'intersects' for r in rows) if rings else None,
                   direct_zone_hits=sum(r['direct_zone'] == 'intersects' for r in rows) if rings else None)
    player = dict(frames=frames, origin=segment.origin, turn=turn_index,
                  duration=round(elapsed, 5), up=up_ramp, down=down_ramp, minimum=minimum,
                  direct=shortcut, summary=summary)
    if obstacles is not None:
        player['conflicts'] = [r['start'] for r in rows if r['obstacle_ids']]
        # 原净空最小的直返段和碰到线缆的直返段可能从不同航点出发。
        risky = [r for r in rows if r['direct_obstacle_ids'] and r['direct_min_m'] is not None]
        if risky:
            row = min(risky, key=lambda r: r['direct_min_m'])
            player['obstacleDirect'] = [row['direct_min_m'], row['start'], row['direct_t'], row['direct_height_m']]
    agl = [None if z is None else location[2] - z for z, location in zip(surface, flight)]
    return summary, rows, player, agl
