"""CSV 巡检和黄山归档共用的坐标、姿态、逐段与返航核验。"""

import csv
from dataclasses import dataclass
from math import isfinite

import numpy as np

from week07.navigation import roundtrip_error, validate_lonlat, waypoint_attitudes, wgs84_to_utm


@dataclass
class Mission:
    name: str
    pixels: np.ndarray
    altitude: np.ndarray
    ids: list[str]
    shots: np.ndarray | None
    targets: np.ndarray | None = None


def _optional(row, field):
    raw = (row.get(field) or '').strip()
    if not raw:
        return None
    value = float(raw)
    if not isfinite(value):
        raise ValueError(f'{field} 须是有限数字')
    return value


def read_inspection(file, terrain, *, default_agl=50.):
    """按 CSV 原始顺序规划；起点是空中返航点。目标高程留空时查表面。"""
    if not isfinite(default_agl) or default_agl <= 0:
        raise ValueError('默认离地高度须为正')
    with file.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if not {'id', 'longitude', 'latitude', 'source'}.issubset(reader.fieldnames or []):
            raise ValueError('CSV 需要 id,longitude,latitude,source')
        rows = list(reader)
    if len(rows) < 2:
        raise ValueError('至少需要起点和一个巡检点')
    ids = [(r['id'] or '').strip() for r in rows]
    if not all(ids) or not all((r['source'] or '').strip() for r in rows):
        raise ValueError('航点 ID 和来源不能为空')
    points = validate_lonlat([[r['longitude'], r['latitude']] for r in rows])
    pixels = terrain.pixels(points)
    altitude = np.full(len(rows), np.nan)
    targets = np.full((len(rows), 3), np.nan)
    for i, row in enumerate(rows):
        height = _optional(row, 'altitude_m')
        agl = _optional(row, 'agl_m')
        if height is not None:
            if agl is not None:
                raise ValueError(f'{ids[i]} 不能同时指定 altitude_m 和 agl_m')
            altitude[i] = height
        else:
            ground = terrain.elevation(*pixels[i])
            if ground is not None:
                altitude[i] = ground + (default_agl if agl is None else agl)
        lon, lat, z = (_optional(row, field) for field in
                       ('target_longitude', 'target_latitude', 'target_altitude_m'))
        if lon is None and lat is None and z is None:
            continue
        if lon is None or lat is None:
            raise ValueError(f'{ids[i]} 的拍摄目标经纬度不完整')
        validate_lonlat([[lon, lat]])
        if z is None:
            z = terrain.elevation(*terrain.pixels([[lon, lat]])[0])
        targets[i] = (lon, lat, z if z is not None else np.nan)

    closed = np.array_equal(points[0], points[-1]) and np.isclose(altitude[0], altitude[-1],
                                                                  rtol=0, atol=1e-8, equal_nan=True)
    if not closed:
        pixels = np.vstack((pixels, pixels[0]))
        altitude = np.append(altitude, altitude[0])
        ids.append(ids[0])
        targets = np.vstack((targets, [np.nan] * 3))
    if len(pixels) < 3:
        raise ValueError('缺少独立的巡检点')
    return Mission(file.stem, pixels, altitude, ids, np.arange(1, len(ids) - 1), targets)


def _summary(checks, threshold):
    known = [(s.minimum_m, i) for i, s in enumerate(checks) if s.minimum_m is not None]
    minimum, critical = min(known, default=(None, None))
    below = sum(s.status(threshold) == 'below' for s in checks)
    missing = sum(bool(s.missing) for s in checks)
    status = 'below' if below else ('unknown' if missing else 'pass')
    return dict(status=status, segments=len(checks), below=below, missing=missing,
                min_known_m=minimum, critical_index=critical)


def _value(number, places=4):
    return round(float(number), places) if number is not None and isfinite(number) else None


def analyse(terrain, mission, threshold=25., *, details=True):
    """返回汇总、逐航点记录和异常航段。所有索引从 0 开始，末点没有出航段。"""
    if not isfinite(threshold) or threshold < 0:
        raise ValueError('最低净空须为非负有限数')
    pixels, altitude = mission.pixels, mission.altitude
    n = len(pixels)
    if n < 2 or pixels.shape != (n, 2) or altitude.shape != (n,) or len(mission.ids) != n:
        raise ValueError('航迹数组长度或维度错误')
    if not np.allclose(pixels[0], pixels[-1], rtol=0, atol=1e-8) or not np.isclose(
            altitude[0], altitude[-1], rtol=0, atol=1e-6, equal_nan=True):
        raise ValueError('回路未闭合')
    lonlat = terrain.lonlat(pixels)
    epsg, xy = wgs84_to_utm(lonlat)
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    error_m = roundtrip_error(lonlat, epsg, xy)
    pixel_error = np.max(np.abs(terrain.pixels(lonlat) - pixels))
    if not np.isfinite(error_m).all() or error_m.max() > .001 or not isfinite(pixel_error) or pixel_error > 1e-6:
        raise ValueError(f'{mission.name} 坐标往返误差超限')
    path = np.column_stack((pixels, altitude))
    checks = [terrain.segment(a, b) for a, b in zip(path, path[1:])]
    summary = _summary(checks, threshold)
    shots = mission.shots
    if shots is not None:
        if not len(shots) or shots[0] < 1 or shots[-1] >= n - 1 or (np.diff(shots) <= 0).any():
            raise ValueError('曝光索引无效')
        returning = int(shots[-1])
    else:
        # 原生组没有曝光索引，全程都检查，仅单列最后一段。
        returning = n - 2
    home = _summary(checks[returning:], threshold)
    ground = np.array([terrain.elevation(*p) for p in pixels], dtype=float)
    agl = altitude - ground
    valid = agl[np.isfinite(agl)]
    summary.update(key=mission.name, epsg=epsg, waypoints=n, distance_xy_m=distance[-1],
                   waypoint_min_known_m=valid.min() if valid.size else None,
                   unknown_waypoints=n - len(valid), below_waypoints=int((agl < threshold).sum()),
                   return_from=returning, return_scope='last_shot' if shots is not None else 'last_leg',
                   return_status=home['status'], return_segments=home['segments'],
                   return_min_known_m=home['min_known_m'], return_missing=home['missing'],
                   return_below=home['below'], max_roundtrip_m=error_m.max(), max_pixel_error=pixel_error)
    critical = summary['critical_index']
    summary['critical_t'] = checks[critical].t if critical is not None else None
    summary['critical_longitude'] = summary['critical_latitude'] = None
    if critical is not None:
        location = pixels[critical] + checks[critical].t * (pixels[critical+1] - pixels[critical])
        summary['critical_longitude'], summary['critical_latitude'] = terrain.lonlat([location])[0]
    issues = [dict(key=mission.name, start=i, end=i+1, returning=i >= returning,
                   status=s.status(threshold), reason=s.missing or 'below_threshold', min_known_m=s.minimum_m, t=s.t)
              for i, s in enumerate(checks) if s.status(threshold) != 'pass']
    rows = []
    if details:
        yaw, pitch, mode = waypoint_attitudes(lonlat, altitude, mission.targets)
        summary['unknown_attitudes'] = int(np.count_nonzero(~np.isfinite(pitch)))
        shoot = set(shots) if shots is not None else set()
        for i, (lon, lat) in enumerate(lonlat):
            leg = checks[i] if i < n-1 else None
            rows.append(dict(key=mission.name, index=i, id=mission.ids[i],
                             longitude=_value(lon, 13), latitude=_value(lat, 13),
                             easting_m=_value(xy[i, 0]), northing_m=_value(xy[i, 1]), epsg=epsg,
                             distance_xy_m=_value(distance[i]), altitude_m=_value(altitude[i]),
                             surface_m=_value(ground[i]), agl_m=_value(agl[i]),
                             yaw_deg=_value(yaw[i], 6), gimbal_pitch_deg=_value(pitch[i], 6),
                             aim=mode[i], exposure=int(i in shoot), return_leg=int(i >= returning and leg is not None),
                             next_status=leg.status(threshold) if leg else '', next_missing=leg.missing if leg else '',
                             next_min_known_m=_value(leg.minimum_m) if leg else None,
                             next_t=_value(leg.t, 9) if leg else None))
    else:
        summary['unknown_attitudes'] = None
    return summary, rows, issues
