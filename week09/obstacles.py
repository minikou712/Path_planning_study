"""静态障碍物用有半径的空间线段表示。输入高程与飞行航点共用米制垂直基准。"""

from dataclasses import dataclass
from math import dist, hypot, isfinite

import numpy as np
from pyproj import Transformer

from week04.mountain_pv_scene import Box
from week07.navigation import transform_points, utm_epsg, validate_lonlat
from week08.missions import Point, closed_segment
from week09.flight import zone_status


def _point_distance(p, a, b):
    direction = b - a
    length2 = direction @ direction
    t = max(0., min(1., (p - a) @ direction / length2)) if length2 else 0.
    return dist(p, a + t * direction)


def segment_distance(a, b, c, d):
    """求两条闭线段的三维最短距离，涵盖近似平行、垂直、退化点和内部相交。"""
    a, b, c, d = np.asarray([a, b, c, d], dtype=float)
    # 无约束解在单位方形内时即为最优解，否则最小值在四条边界之一。
    u, v = b - a, d - c
    (s, t), _, rank, _ = np.linalg.lstsq(np.column_stack((u, -v)), c - a, rcond=None)
    if rank == 2 and 0 <= s <= 1 and 0 <= t <= 1:
        return dist(a + s * u, c + t * v)
    return min(_point_distance(a, c, d), _point_distance(b, c, d),
               _point_distance(c, a, b), _point_distance(d, a, b))


@dataclass(frozen=True)
class Barrier:
    box: Box
    a: tuple
    b: tuple
    radius: float


class Obstacles:
    """各地块统一投影到自身 UTM 带。保留像元坐标供地形预演叠加显示。"""

    def __init__(self, geojson, grid, margin=3.):
        if not isfinite(margin) or margin < 0:
            raise ValueError('障碍物缓冲距离须为非负有限数')
        if geojson.get('type') != 'FeatureCollection' or not geojson.get('features'):
            raise ValueError('障碍物图层需要非空的 WGS84 GeoJSON FeatureCollection')
        self.margin = margin
        self.simulated = geojson.get('simulated') is True
        self.barriers = []
        self.drawings = []
        epsg = utm_epsg(*grid.lonlat([[0, 0]])[0])
        self.projection = Transformer.from_crs(4326, epsg, always_xy=True)
        names = set()
        for feature in geojson['features']:
            props = feature['properties']
            name = props.get('name')
            if not isinstance(name, str) or not name.strip() or name in names or '|' in name:
                raise ValueError('障碍物 name 不能为空、重复或包含 |')
            names.add(name)
            radius = float(props['radius_m'])
            if not isfinite(radius) or radius <= 0:
                raise ValueError(f'{name} 的 radius_m 须为正数')
            geometry = feature['geometry']
            coords = np.asarray(geometry['coordinates'], dtype=float)
            if geometry['type'] == 'Point':
                height = float(props['height_m'])
                if coords.shape != (3,) or not isfinite(height) or height <= 0:
                    raise ValueError(f'{name} 需要三维底点和正的 height_m')
                coords = np.vstack((coords, coords + [0, 0, height]))
            elif geometry['type'] != 'LineString':
                raise ValueError('障碍物仅支持三维 Point 或 LineString')
            if coords.ndim != 2 or coords.shape[1] != 3 or len(coords) < 2 or not np.isfinite(coords).all():
                raise ValueError(f'{name} 需要经度、纬度、同基准高程')
            lonlat = validate_lonlat(coords[:, :2])
            xy = transform_points(self.projection, lonlat)
            vertices = np.column_stack((xy, coords[:, 2])).tolist()
            for a, b in zip(vertices, vertices[1:]):
                box = Box(name, *sorted((a[0], b[0])), *sorted((a[1], b[1])), *sorted((a[2], b[2])))
                self.barriers.append(Barrier(box, tuple(a), tuple(b), radius))
            local = np.column_stack((grid.pixels(lonlat), coords[:, 2]))
            self.drawings.append(dict(name=name, radius=radius, vertices=local.tolist()))

    def coordinates(self, points):
        xy = transform_points(self.projection, [(p.lon, p.lat) for p in points])
        return [(float(x), float(y), p.altitude) for (x, y), p in zip(xy, points)]

    def return_hits(self, point, home, direct_h, ground):
        if direct_h is None:
            if ground is None:
                raise ValueError('原地降落缺少地表高程')
            return self.hits(point, (*point[:2], ground))
        start = (*point[:2], direct_h)
        finish = (*home[:2], direct_h)
        return self.hits(point, start) | self.hits(start, finish) | self.hits(finish, home)

    def hits(self, a, b):
        names = set()
        for obstacle in self.barriers:
            limit = obstacle.radius + self.margin + 1e-7
            if not obstacle.box.intersects(a, b, limit):
                continue
            if segment_distance(a, b, obstacle.a, obstacle.b) <= limit:
                names.add(obstacle.box.name)
        return names

    def clearance(self, path):
        """到障碍物外表面的最小间距，尚未扣减缓冲距离。"""
        return min(segment_distance(a, b, o.a, o.b) - o.radius
                   for a, b in zip(path, path[1:]) for o in self.barriers)

    def _bypass(self, a, b, grid, rings, minimum, ceiling):
        """固定两端，在中点横移或上移 1～30 米，逐段复核后选最短的可行折线。"""
        if self.hits(a, a) or self.hits(b, b):
            return None
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = hypot(dx, dy)
        if not length:
            return None
        center = (np.array(a) + b) / 2
        directions = np.array([[-dy / length, dx / length, 0],
                               [dy / length, -dx / length, 0], [0, 0, 1]])
        candidates = [center + step * direction for step in range(1, 31) for direction in directions]
        candidates.sort(key=lambda p: dist(a, p) + dist(p, b))
        endpoints = transform_points(self.projection, [a[:2], b[:2]], 'INVERSE')
        start, end = grid.pixels(endpoints).tolist()
        for x, y, z in candidates:
            mid = (float(x), float(y), round(float(z), 4))
            if mid[2] > ceiling or self.hits(a, mid) or self.hits(mid, b):
                continue
            lon, lat = self.projection.transform(x, y, direction='INVERSE', errcheck=True)
            pixel = grid.pixels([[lon, lat]])[0].tolist()
            ground = grid.elevation(*pixel)
            if ground is None:
                continue
            if any(zone_status(p, pixel, rings) == 'intersects' or
                   grid.segment((*p, h), (*pixel, mid[2])).status(minimum) != 'pass'
                   for p, h in ((start, a[2]), (end, b[2]))):
                continue
            return lon, lat, mid[2], ground
        return None

    def detour(self, segment, grid, model, rings, max_height, max_points):
        """保留原始航点及其动作。仅为冲突航段插入无拍照动作的候选点。"""
        original = segment.points
        if segment.retrace:
            original = original[:segment.last - segment.first + 1]
        positions = self.coordinates(original)
        if self.hits((*positions[0][:2], segment.origin), positions[0]):
            return None
        points = [original[0]]
        for i, (a, b) in enumerate(zip(positions, positions[1:])):
            if self.hits(a, b):
                bypass = self._bypass(a, b, grid, rings, model.clearance_m, segment.origin + max_height)
                if bypass is None:
                    return None
                points.append(Point(-1, *bypass, original[i].yaw, original[i].pitch, False))
            points.append(original[i+1])
        candidate = closed_segment(points, 0, len(points) - 1)
        if len(candidate.points) > max_points:
            return None
        return candidate
