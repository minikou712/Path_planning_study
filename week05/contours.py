"""从规则 DEM 提取连续等高线，平滑只用于生成候选线。"""

from collections.abc import Sequence
from math import ceil, dist

from week04.mountain_pv_scene import MountainPVScene

Point2D = tuple[float, float]


def _smooth_dem(grid):
    """沿两轴分别应用 [1, 2, 1] / 4 离散高斯核，边界复制。"""
    def smooth(row):
        padded = (row[0], *row, row[-1])
        return [(a + 2 * b + c) / 4 for a, b, c in zip(padded, padded[1:], padded[2:])]

    rows = [smooth(row) for row in grid]
    columns = [smooth(col) for col in zip(*rows)]
    return list(zip(*columns))


def _key(point: Point2D) -> tuple[float, float]:
    return round(point[0], 6), round(point[1], 6)


def _interpolate(a: tuple[float, float, float], b: tuple[float, float, float], level: float) -> Point2D:
    if abs(b[2] - a[2]) < 1e-12:
        return a[0], a[1]
    ratio = (level - a[2]) / (b[2] - a[2])
    return a[0] + ratio * (b[0] - a[0]), a[1] + ratio * (b[1] - a[1])


def _marching_square_segments(scene, grid, level):
    """角点逆时针从左下开始。半开判定确保相邻单元共享同一个交点。"""
    segments = []
    for row, (y0, y1) in enumerate(zip(scene.ys, scene.ys[1:])):
        lower, upper = grid[row], grid[row + 1]
        for col, (x0, x1) in enumerate(zip(scene.xs, scene.xs[1:])):
            values = (lower[col], lower[col + 1], upper[col + 1], upper[col])
            if level <= min(values) or level > max(values):
                continue
            corners = ((x0, y0, values[0]), (x1, y0, values[1]),
                       (x1, y1, values[2]), (x0, y1, values[3]))
            hits = [_interpolate(a, b, level)
                    for a, b in zip(corners, (*corners[1:], corners[0]))
                    if (a[2] >= level) != (b[2] >= level)]
            if len(hits) == 4:
                # 双线性鞍点判别，翻转高低两组对角时拓扑也保持一致。
                a, b, c, d = (v - level for v in values)
                if a * c < b * d:
                    hits = hits[1:] + hits[:1]
            for start, end in zip(hits[::2], hits[1::2]):
                if _key(start) != _key(end):
                    segments.append((start, end))
    return segments


def _stitch_segments(segments: Sequence[tuple[Point2D, Point2D]]) -> list[tuple[Point2D, ...]]:
    unused = set(range(len(segments)))
    adjacency: dict[tuple[float, float], list[int]] = {}
    for index, (start, end) in enumerate(segments):
        adjacency.setdefault(_key(start), []).append(index)
        adjacency.setdefault(_key(end), []).append(index)

    polylines: list[tuple[Point2D, ...]] = []
    while unused:
        edge_index = min(unused)
        start, end = segments[edge_index]
        unused.remove(edge_index)
        path = [start, end]

        def extend(at_start: bool) -> None:
            while True:
                anchor = path[0] if at_start else path[-1]
                candidates = [
                    candidate for candidate in adjacency[_key(anchor)] if candidate in unused
                ]
                if not candidates:
                    return
                candidate = min(candidates)
                unused.remove(candidate)
                first, second = segments[candidate]
                next_point = second if _key(first) == _key(anchor) else first
                if at_start:
                    path.insert(0, next_point)
                else:
                    path.append(next_point)

        extend(False)
        extend(True)
        polylines.append(tuple(path))
    return polylines


def contour_polylines(scene: MountainPVScene, spacing_m: float):
    """以半个层距为起始偏移，返回 (地形高程, 水平折线) 序列。"""
    grid = _smooth_dem(scene.Z)
    low, high = min(map(min, grid)), max(map(max, grid))
    for index in range(ceil((high - low) / spacing_m)):
        level = low + (index + 0.5) * spacing_m
        for line in _stitch_segments(_marching_square_segments(scene, grid, level)):
            if sum(dist(a, b) for a, b in zip(line, line[1:])) >= 2.0:
                yield level, line
