"""第 2 周统一 20×20 基准地图与精确连续几何净空检测。

沿用第 1 周的栅格坐标约定：
- 地图为字符串元组 ``grid[row][col]``，整数 ``(row, col)`` 表示格子中心。
- 每个障碍格 ``(r, c)`` 占据闭正方形 ``[r - 0.5, r + 0.5] × [c - 0.5, c + 0.5]``。
- 地图分辨率为 ``RESOLUTION = 1.0`` 米/格，物理尺寸为 ``20 m × 20 m``。

本模块仅使用 Python 标准库，为 A*、Theta*、RRT* 与连续样条平滑提供完全一致的
碰撞判定和精确欧氏净空（clearance）计算。
"""

from functools import lru_cache
from math import dist, hypot, inf


RESOLUTION: float = 1.0
START: tuple[int, int] = (1, 1)
GOAL: tuple[int, int] = (18, 18)


def _build_benchmark_grid() -> tuple[str, ...]:
    rows = [["."] * 20 for _ in range(20)]
    # 交错的三块矩形障碍区，形成带 4 m 通道和典型转角的 S 形绕障场景。
    for r in range(0, 13):
        for c in range(5, 7):
            rows[r][c] = "#"
    for r in range(6, 20):
        for c in range(11, 13):
            rows[r][c] = "#"
    for r in range(10, 14):
        for c in range(15, 18):
            rows[r][c] = "#"
    return tuple("".join(row) for row in rows)


BENCHMARK_GRID: tuple[str, ...] = _build_benchmark_grid()


@lru_cache(maxsize=64)
def extract_obstacles(grid: tuple[str, ...]) -> tuple[tuple[int, int], ...]:
    """提取地图中所有障碍格的 (row, col) 坐标。"""
    return tuple(
        (r, c)
        for r, row in enumerate(grid)
        for c, cell in enumerate(row)
        if cell == "#"
    )


def point_in_bounds(point: tuple[float, float], grid: tuple[str, ...]) -> bool:
    """判断连续坐标点是否落在地图外框 [-0.5, rows-0.5] × [-0.5, cols-0.5] 内。"""
    r, c = point
    rows = len(grid)
    cols = len(grid[0]) if rows else 0
    return -0.5 <= r <= rows - 0.5 and -0.5 <= c <= cols - 0.5


def _point_to_aabb_signed_distance(
    r: float, c: float, r_min: float, r_max: float, c_min: float, c_max: float
) -> float:
    """点到闭矩形的有符号欧氏距离：外部 > 0，边界 = 0，内部 < 0。"""
    dr = max(r_min - r, 0.0, r - r_max)
    dc = max(c_min - c, 0.0, c - c_max)
    if dr > 0.0 or dc > 0.0:
        return hypot(dr, dc)
    return -min(r - r_min, r_max - r, c - c_min, c_max - c)


def _point_to_segment_distance(
    p: tuple[float, float], a: tuple[float, float], b: tuple[float, float]
) -> float:
    """点到线段的精确欧氏距离。"""
    ar, ac = a
    br, bc = b
    dr = br - ar
    dc = bc - ac
    len_sq = dr * dr + dc * dc
    if len_sq == 0.0:
        return hypot(p[0] - ar, p[1] - ac)
    t = ((p[0] - ar) * dr + (p[1] - ac) * dc) / len_sq
    t = max(0.0, min(1.0, t))
    proj_r = ar + t * dr
    proj_c = ac + t * dc
    return hypot(p[0] - proj_r, p[1] - proj_c)


def _segment_intersects_aabb(
    a: tuple[float, float],
    b: tuple[float, float],
    r_min: float,
    r_max: float,
    c_min: float,
    c_max: float,
) -> bool:
    """Liang-Barsky 线段与闭 AABB 相交检测（含触及边界或格角）。"""
    ar, ac = a
    dr = b[0] - ar
    dc = b[1] - ac
    t_min = 0.0
    t_max = 1.0

    for origin, delta, low, high in (
        (ar, dr, r_min, r_max),
        (ac, dc, c_min, c_max),
    ):
        if delta == 0.0:
            if origin < low or origin > high:
                return False
        else:
            inv = 1.0 / delta
            t1 = (low - origin) * inv
            t2 = (high - origin) * inv
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > t_min:
                t_min = t1
            if t2 < t_max:
                t_max = t2
            if t_min > t_max:
                return False
    return True


def point_clearance(
    point: tuple[float, float],
    grid: tuple[str, ...],
    resolution: float = RESOLUTION,
) -> float:
    """计算连续点到最近障碍物的有符号欧氏净空（米）。越界或障碍内返回 <= 0。"""
    r, c = point
    rows = len(grid)
    cols = len(grid[0]) if rows else 0
    oob = max(-0.5 - r, r - (rows - 0.5), -0.5 - c, c - (cols - 0.5))
    if oob > 0.0:
        return -oob * resolution

    obstacles = extract_obstacles(grid)
    if not obstacles:
        return inf

    best = inf
    for obs_r, obs_c in obstacles:
        d = _point_to_aabb_signed_distance(
            r, c, obs_r - 0.5, obs_r + 0.5, obs_c - 0.5, obs_c + 0.5
        )
        if d < best:
            best = d
    return best * resolution


def segment_clearance(
    a: tuple[float, float],
    b: tuple[float, float],
    grid: tuple[str, ...],
    resolution: float = RESOLUTION,
) -> float:
    """计算线段 a->b 到所有障碍物 AABB 的精确最小净空（米）。触及边界/格角返回 <= 0。"""
    if not point_in_bounds(a, grid) or not point_in_bounds(b, grid):
        return min(
            point_clearance(a, grid, resolution=resolution),
            point_clearance(b, grid, resolution=resolution),
        )

    obstacles = extract_obstacles(grid)
    if not obstacles:
        return inf

    ar, ac = a
    br, bc = b
    seg_r_min = min(ar, br)
    seg_r_max = max(ar, br)
    seg_c_min = min(ac, bc)
    seg_c_max = max(ac, bc)

    best = inf
    for obs_r, obs_c in obstacles:
        r_min = obs_r - 0.5
        r_max = obs_r + 0.5
        c_min = obs_c - 0.5
        c_max = obs_c + 0.5

        # 快速包围盒剪枝：若包围盒间距已不小于当前最小距离，无需细算。
        if best > 0.0:
            box_dr = max(r_min - seg_r_max, 0.0, seg_r_min - r_max)
            box_dc = max(c_min - seg_c_max, 0.0, seg_c_min - c_max)
            if box_dr >= best or box_dc >= best:
                continue

        if _segment_intersects_aabb(a, b, r_min, r_max, c_min, c_max):
            da = _point_to_aabb_signed_distance(ar, ac, r_min, r_max, c_min, c_max)
            db = _point_to_aabb_signed_distance(br, bc, r_min, r_max, c_min, c_max)
            d = min(0.0, da, db)
            if d < best:
                best = d
            continue

        da = _point_to_aabb_signed_distance(ar, ac, r_min, r_max, c_min, c_max)
        db = _point_to_aabb_signed_distance(br, bc, r_min, r_max, c_min, c_max)
        d = min(
            da,
            db,
            _point_to_segment_distance((r_min, c_min), a, b),
            _point_to_segment_distance((r_min, c_max), a, b),
            _point_to_segment_distance((r_max, c_min), a, b),
            _point_to_segment_distance((r_max, c_max), a, b),
        )
        if d < best:
            best = d

    return best * resolution


def segment_is_free(
    a: tuple[float, float],
    b: tuple[float, float],
    grid: tuple[str, ...],
    clearance_margin: float = 0.0,
    resolution: float = RESOLUTION,
) -> bool:
    """判定线段全程净空是否严格大于安全裕度 clearance_margin（米）。"""
    return segment_clearance(a, b, grid, resolution=resolution) > clearance_margin


def path_length(
    path: list[tuple[float, float]] | tuple[tuple[float, float], ...],
    resolution: float = RESOLUTION,
) -> float:
    """计算折线路径的欧氏总长度（米）。"""
    if len(path) < 2:
        return 0.0
    return sum(dist(p, q) for p, q in zip(path, path[1:])) * resolution
