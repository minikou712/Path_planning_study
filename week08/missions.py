"""以第 7 周的已核验航段为最小单位。分段仅供模拟，各段起点下方为假设的起飞点。"""

import csv
from dataclasses import dataclass, replace
from math import isfinite


@dataclass(frozen=True)
class Point:
    index: int
    lon: float
    lat: float
    altitude: float
    ground: float
    yaw: float
    pitch: float
    photo: bool

    @property
    def position(self):
        return self.lon, self.lat, self.altitude


@dataclass(frozen=True)
class Segment:
    first: int
    last: int
    points: list[Point]
    retrace: bool

    @property
    def origin(self):
        return self.points[0].ground

    @property
    def heights(self):
        return [round(p.altitude - self.origin, 4) for p in self.points]


def read_routes(path, key=None):
    required = {'key', 'index', 'longitude', 'latitude', 'altitude_m', 'surface_m', 'agl_m',
                'yaw_deg', 'gimbal_pitch_deg', 'exposure', 'next_status', 'next_missing',
                'next_min_known_m'}
    routes = {}
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if not required.issubset(reader.fieldnames or []):
            raise ValueError('请使用第 7 周生成的 waypoints.csv')
        for row in reader:
            if not row['key']:
                raise ValueError('航迹 key 不能为空')
            if key is None or key == row['key']:
                routes.setdefault(row['key'], []).append(row)
    if not routes:
        raise ValueError(f'未找到航迹 {key or path}')
    return routes


def _number(row, field):
    try:
        value = float(row[field])
    except (ValueError, TypeError):
        raise ValueError(f"航点 {row['index']} 缺少有效的 {field}") from None
    if not isfinite(value):
        raise ValueError(f"航点 {row['index']} 的 {field} 非有限数")
    return value


def checked_points(rows, clearance):
    """整条拒绝缺测、未通过或被截断的输入，避免跳过坏点后拼出未经检查的直线。"""
    if len(rows) < 2 or not isfinite(clearance) or clearance < 0:
        raise ValueError('航点数或净空阈值不合法')
    for i, row in enumerate(rows):
        if row['index'] != str(i):
            raise ValueError(f'航点索引应从 0 连续递增，期望 {i}')
        if i == len(rows) - 1:
            if any(row[k] for k in ('next_status', 'next_missing', 'next_min_known_m')):
                raise ValueError('末点仍包含出航段，输入可能被截断')
        elif row['next_status'] != 'pass' or row['next_missing']:
            raise ValueError(f"航段 {i}→{i+1} 净空未通过 ({row['next_status']}, {row['next_missing']})")
        elif _number(row, 'next_min_known_m') < clearance:
            raise ValueError(f'航段 {i}→{i+1} 低于净空阈值')

    points = []
    for i, row in enumerate(rows):
        lon, lat, altitude, ground, agl, yaw, pitch = (
            _number(row, name) for name in ('longitude', 'latitude', 'altitude_m', 'surface_m',
                                           'agl_m', 'yaw_deg', 'gimbal_pitch_deg'))
        if not (-180 <= lon <= 180 and -90 <= lat <= 90 and -180 <= yaw <= 180 and -90 <= pitch <= 35):
            raise ValueError(f'航点 {i} 坐标或姿态超限')
        if abs(altitude - ground - agl) > .0002 or agl < clearance:
            raise ValueError(f'航点 {i} 相对地表高度不一致或不足')
        if row['exposure'] not in ('0', '1'):
            raise ValueError(f'航点 {i} 拍照标志异常')
        point = Point(i, lon, lat, altitude, ground, yaw, pitch, row['exposure'] == '1')
        if points and points[-1].position == point.position:
            raise ValueError(f'相邻航点 {i-1} 与 {i} 重合')
        points.append(point)
    if points[0].position != points[-1].position:
        raise ValueError('输入航迹未闭合')
    return points


def closed_segment(points, first, last):
    """共享边界上的拍照归前一段。返程重用已核验的反向航段，保持同一位置的相机朝向。"""
    path = points[first:last + 1]
    if first:
        path[0] = replace(path[0], photo=False)
    retrace = path[-1].position != path[0].position
    if retrace:
        path.extend(replace(point, photo=False) for point in path[-2::-1])
    return Segment(first, last, path, retrace)


def split_route(points, max_points=99, min_height=2., max_height=120.):
    """短回路直接保留。长回路逐段改变模拟起飞基准，预留原路返航所需点数。"""
    if not 3 <= max_points <= 65536 or not 0 < min_height < max_height or not isfinite(max_height):
        raise ValueError('分段参数不合法')
    if len(points) <= max_points:
        whole = closed_segment(points, 0, len(points) - 1)
        if all(min_height <= h <= max_height for h in whole.heights):
            return [whole]

    segments = []
    first = 0
    while first < len(points) - 1:
        origin = points[first].ground
        last = first
        limit = min(len(points), first + (max_points - 1) // 2 + 1)
        for i in range(first, limit):
            height = round(points[i].altitude - origin, 4)
            if not min_height <= height <= max_height:
                break
            last = i
        if last == first:
            raise ValueError(f'航段 {first}→{first+1} 超出相对起飞点高度范围')
        segments.append(closed_segment(points, first, last))
        first = last
    return segments
