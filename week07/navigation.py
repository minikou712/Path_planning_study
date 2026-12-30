"""WGS84 经度在前。平面长度用局部 UTM，方位以 WGS84 真北为零，顺时针为正。"""

from functools import lru_cache
from math import floor

import numpy as np
from pyproj import Geod, Transformer


GEOD = Geod(ellps='WGS84')


def validate_lonlat(points):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) == 0:
        raise ValueError('经纬度必须为非空的 N×2 数组')
    if not np.isfinite(points).all() or (np.abs(points) > [180, 90]).any():
        raise ValueError('经纬度超出 WGS84 范围')
    return points


def utm_epsg(lon, lat):
    """用起点定带，整条局部任务在同一带中计算，含挪威与斯瓦尔巴特殊带。"""
    if not (-180 <= lon <= 180 and -80 <= lat <= 84):
        raise ValueError('超出 UTM 适用范围')
    zone = min(60, floor((lon + 180) / 6) + 1)
    if 56 <= lat < 64 and 3 <= lon < 12:
        zone = 32
    elif 72 <= lat <= 84 and 0 <= lon < 42:
        zone = (31, 33, 35, 37)[np.searchsorted([9, 21, 33], lon, side='right')]
    return (32600 if lat >= 0 else 32700) + zone


@lru_cache(maxsize=16)
def _projection(epsg):
    return Transformer.from_crs(4326, epsg, always_xy=True)


def transform_points(transformer, points, direction='FORWARD'):
    """传入单个点时向 PyProj 提供标量，批量时保留 NumPy 数组。"""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    coords = points[0] if len(points) == 1 else points.T
    return np.column_stack(transformer.transform(*coords, direction=direction, errcheck=True))


def _inverse_geodesic(starts, ends):
    if len(starts) == 1:
        result = GEOD.inv(*starts[0], *ends[0])
        return tuple(np.atleast_1d(value) for value in result)
    return GEOD.inv(*starts.T, *ends.T)


def wgs84_to_utm(lonlat):
    points = validate_lonlat(lonlat)
    if np.any((points[:, 1] < -80) | (points[:, 1] > 84)):
        raise ValueError('超出 UTM 适用范围')
    epsg = utm_epsg(*points[0])
    xy = transform_points(_projection(epsg), points)
    return epsg, xy


def utm_to_wgs84(epsg, xy):
    return transform_points(_projection(epsg), xy, 'INVERSE')


def roundtrip_error(lonlat, epsg, xy):
    restored = utm_to_wgs84(epsg, xy)
    return _inverse_geodesic(np.asarray(lonlat), restored)[2]


def waypoint_attitudes(lonlat, altitude, targets=None):
    """未指定目标时沿下一航段正射，末点沿用入航方向。目标为经纬度与同基准高程。"""
    lonlat = validate_lonlat(lonlat)
    altitude = np.asarray(altitude, dtype=float)
    n = len(lonlat)
    if altitude.shape != (n,):
        raise ValueError('航点数与高程数不一致')
    yaw = np.zeros(n)
    pitch = np.full(n, -90.)
    mode = np.full(n, 'nadir', dtype='U16')
    azimuth, back, length = _inverse_geodesic(lonlat[:-1], lonlat[1:])
    moving = np.flatnonzero(length > 1e-6)
    if len(moving):
        # 悬停或纯升降时保持上一个入航方向，起点连续重复时取首个水平航段。
        previous = np.searchsorted(moving, np.arange(n)) - 1
        yaw[:] = np.where(previous < 0, azimuth[moving[0]], back[moving[previous]] + 180.)
        yaw[moving] = azimuth[moving]
    else:
        mode[:] = 'north_default'
    if targets is not None:
        targets = np.asarray(targets, dtype=float)
        if targets.shape != (n, 3):
            raise ValueError('目标应逐点给出经度、纬度和高程')
        selected = np.flatnonzero(~np.isnan(targets).all(axis=1))
        if len(selected):
            target_xy = validate_lonlat(targets[selected, :2])
            bearing, _, distance = _inverse_geodesic(lonlat[selected], target_xy)
            height = targets[selected, 2] - altitude[selected]
            side = distance > 1e-6
            yaw[selected[side]] = bearing[side]
            pitch[selected] = np.rad2deg(np.arctan2(height, distance))
            mode[selected] = 'target'
            unknown = ~np.isfinite(height) | (~side & (np.abs(height) < 1e-6))
            pitch[selected[unknown]] = np.nan
            mode[selected[unknown]] = 'target_unknown'
    return (yaw + 180.) % 360. - 180., pitch, mode
