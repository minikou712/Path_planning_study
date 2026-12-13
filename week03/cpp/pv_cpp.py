"""光伏方阵二维覆盖路径规划（CPP）：航带间距、扫描线裁剪、禁飞区绕避、主航向角优化与多架次切分。

本模块仅使用 Python 标准库（绘图延迟导入 Matplotlib），完整覆盖光伏全站普查的
核心二维几何规划流程：
1. 相机几何：根据航高、水平视场角（HFOV）与旁向重叠率计算成像幅宽与航带间距；
2. 旋转扫描线：将不规则光伏多边形与安全外扩后的禁飞区旋转至水平，用半开边规则
   求扫描区间并做一维区间差集；
3. 禁飞区安全绕避：相邻扫描段过渡及起降点往返若会穿障，通过外扩禁飞区顶点的
   局部可见性图求最短无碰撞绕行折线；
4. 主航向角优化：遍历 0°～175° 比较总航程、转弯次数与空飞占比；
5. 多架次切分：按单架次最大航程切分为从起降点出发并闭合的多条安全航线。

在项目根目录运行：
    python -B -m week03.cpp.pv_cpp
    python -B -m week03.cpp.pv_cpp --save week03/outputs/cpp_heading_and_sorties.png
"""

import argparse
from dataclasses import dataclass
from heapq import heappop, heappush
from math import acos, cos, dist, hypot, inf, isfinite, radians, sin, tan
from pathlib import Path


# 对照《路径规划学习笔记》第六部分，按 6.1 → 6.5 阅读：
# 6.1 算航带间距；6.2 生成合法扫描段；6.3 把扫描段安全串起来；
# 6.4 比较不同主航向；6.5 按返航预算拆成闭合架次。


Point2D = tuple[float, float]
Polygon2D = tuple[Point2D, ...]
Segment2D = tuple[Point2D, Point2D]


def _rotate_point(pt: Point2D, angle_rad: float) -> Point2D:
    c, s = cos(angle_rad), sin(angle_rad)
    return (pt[0] * c - pt[1] * s, pt[0] * s + pt[1] * c)


def _rotate_polygon(poly: Polygon2D, angle_rad: float) -> Polygon2D:
    return tuple(_rotate_point(p, angle_rad) for p in poly)


def _translate_polygon(poly: Polygon2D, dx: float, dy: float) -> Polygon2D:
    return tuple((p[0] + dx, p[1] + dy) for p in poly)


def _build_default_pv_scene() -> tuple[Polygon2D, tuple[Polygon2D, ...], Point2D]:
    """构建主排向倾角 25° 的不规则光伏方阵与内部升压站禁飞区。"""
    tilt = radians(25.0)
    # 局部坐标系下约 180 m × 115 m 的不规则梯形/五边形光伏方阵（CCW）
    local_outer: Polygon2D = (
        (0.0, 0.0),
        (178.0, 0.0),
        (192.0, 62.0),
        (158.0, 114.0),
        (12.0, 108.0),
    )
    # 内部矩形禁飞区（模拟升压站 / 35kV 杆塔禁飞区，CCW）
    local_nfz: Polygon2D = (
        (78.0, 38.0),
        (110.0, 38.0),
        (110.0, 70.0),
        (78.0, 70.0),
    )
    outer_rot = _rotate_polygon(local_outer, tilt)
    nfz_rot = _rotate_polygon(local_nfz, tilt)
    min_x = min(p[0] for p in outer_rot)
    min_y = min(p[1] for p in outer_rot)
    dx, dy = 25.0 - min_x, 20.0 - min_y
    return (
        _translate_polygon(outer_rot, dx, dy),
        (_translate_polygon(nfz_rot, dx, dy),),
        (0.0, 0.0),
    )


PV_POLYGON, NO_FLY_ZONES, DEPOT = _build_default_pv_scene()


@dataclass(frozen=True)
class BoustrophedonCell:
    """Boustrophedon 单元分解后的单个无障碍子单元。"""

    cell_id: int
    segments: tuple[Segment2D, ...]


@dataclass(frozen=True)
class CPPPlan:
    """单个主航向角下的覆盖路径规划结果。"""

    heading_deg: float
    swath_spacing_m: float
    waypoints: tuple[Point2D, ...]
    sweep_segments: tuple[Segment2D, ...]
    sweep_length_m: float
    transition_length_m: float
    total_length_m: float
    turn_count: int
    deadhead_ratio: float
    coverage_ratio: float
    cells: tuple[BoustrophedonCell, ...] = ()


@dataclass(frozen=True)
class HeadingSweepResult:
    """0°～175° 主航向角遍历优化结果。"""

    best: CPPPlan
    worst: CPPPlan
    records: tuple[CPPPlan, ...]


@dataclass(frozen=True)
class CPPSortie:
    """切分后的单个闭合覆盖架次。"""

    sortie_id: int
    waypoints: tuple[Point2D, ...]
    length_m: float


@dataclass(frozen=True)
class SortieSplitResult:
    """多架次切分结果。"""

    feasible: bool
    reason: str
    max_sortie_length_m: float
    sorties: tuple[CPPSortie, ...]
    total_length_m: float
    breakpoints: tuple[Point2D, ...] = ()


def _require_finite_float(
    name: str,
    value: float,
    *,
    gt: float | None = None,
    ge: float | None = None,
    lt: float | None = None,
    le: float | None = None,
) -> float:
    """校验有限实数参数，显式拒绝 bool、NaN、Inf 与越界值。"""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite real number, got {value!r}")
    val = float(value)
    if not isfinite(val):
        raise ValueError(f"{name} must be finite, got {value!r}")
    if gt is not None and not (val > gt):
        raise ValueError(f"{name} must be > {gt}, got {val}")
    if ge is not None and not (val >= ge):
        raise ValueError(f"{name} must be >= {ge}, got {val}")
    if lt is not None and not (val < lt):
        raise ValueError(f"{name} must be < {lt}, got {val}")
    if le is not None and not (val <= le):
        raise ValueError(f"{name} must be <= {le}, got {val}")
    return val


# 6.1 相机几何：扫幅与航带间距。支持直接指定 spacing 或由相机参数推导。
def compute_swath_spacing(
    altitude_m: float, hfov_deg: float, side_overlap: float
) -> tuple[float, float]:
    """根据飞行高度、水平视场角（度）与旁向重叠率 [0, 1) 计算 (幅宽, 航带间距)（米）。"""
    alt = _require_finite_float("altitude_m", altitude_m, gt=0.0)
    hfov = _require_finite_float("hfov_deg", hfov_deg, gt=0.0, lt=180.0)
    overlap = _require_finite_float("side_overlap", side_overlap, ge=0.0, lt=1.0)
    # 相机垂直向下时，半边视野是直角三角形：半幅宽 = 航高 × tan(半视场角)。
    # 幅宽 30 m、旁向重叠 60% 时，相邻航带中心线只相隔 12 m。
    footprint = 2.0 * alt * tan(radians(hfov * 0.5))
    spacing = footprint * (1.0 - overlap)
    return footprint, spacing


def resolve_swath_params(
    *,
    spacing: float | None = None,
    altitude_m: float | None = None,
    hfov_deg: float | None = None,
    side_overlap: float | None = None,
    default_spacing: float = 12.0,
) -> tuple[float, float | None]:
    """解析航带间距与真实成像幅宽：支持直接传 spacing，或由相机三参推导。"""
    def_sp = _require_finite_float("default_spacing", default_spacing, gt=0.0)
    cam_vals = (altitude_m, hfov_deg, side_overlap)
    provided_cam = sum(v is not None for v in cam_vals)
    if provided_cam == 0:
        resolved = def_sp if spacing is None else _require_finite_float("spacing", spacing, gt=0.0)
        return resolved, None
    if provided_cam < 3:
        raise ValueError(
            "altitude_m, hfov_deg, and side_overlap must all be provided together"
        )
    if spacing is not None:
        raise ValueError(
            "Provide either spacing or camera parameters (altitude_m, hfov_deg, side_overlap), not both"
        )
    assert altitude_m is not None and hfov_deg is not None and side_overlap is not None
    footprint, derived_spacing = compute_swath_spacing(altitude_m, hfov_deg, side_overlap)
    return derived_spacing, footprint


def _signed_area(poly: Polygon2D) -> float:
    area = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        area += x1 * y2 - x2 * y1
    return 0.5 * area


def _ensure_ccw(poly: Polygon2D) -> Polygon2D:
    return poly if _signed_area(poly) >= 0.0 else poly[::-1]


# 6.2 / 6.3 共用的禁飞区缓冲：先给障碍留出安全距离，再裁剪航带或判断过渡能否直飞。
def inflate_convex_polygon(poly: Polygon2D, buffer_m: float) -> Polygon2D:
    """将凸多边形沿各边外法线方向精确外扩 buffer_m（米）。"""
    ccw = _ensure_ccw(poly)
    if buffer_m <= 0.0:
        return ccw

    n = len(ccw)
    offset_lines: list[tuple[Point2D, Point2D]] = []
    for i in range(n):
        p1 = ccw[i]
        p2 = ccw[(i + 1) % n]
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        length = hypot(dx, dy)
        if length == 0.0:
            continue
        # CCW 多边形右侧为外法线：(dy/L, -dx/L)
        nx, ny = dy / length, -dx / length
        offset_lines.append(((p1[0] + nx * buffer_m, p1[1] + ny * buffer_m), (dx, dy)))

    # 平移的是每条边所在的直线；相邻直线的交点才是外扩后的角点。
    m = len(offset_lines)
    inflated: list[Point2D] = []
    for i in range(m):
        p1, d1 = offset_lines[i]
        p2, d2 = offset_lines[(i + 1) % m]
        denom = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(denom) < 1e-12:
            inflated.append(p2)
            continue
        t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / denom
        inflated.append((p1[0] + t * d1[0], p1[1] + t * d1[1]))
    return tuple(inflated)


def _point_on_segment(p: Point2D, a: Point2D, b: Point2D, eps: float = 1e-9) -> bool:
    cross = abs((p[0] - a[0]) * (b[1] - a[1]) - (p[1] - a[1]) * (b[0] - a[0]))
    if cross > eps * max(1.0, dist(a, b)):
        return False
    return (
        min(a[0], b[0]) - eps <= p[0] <= max(a[0], b[0]) + eps
        and min(a[1], b[1]) - eps <= p[1] <= max(a[1], b[1]) + eps
    )


def point_in_polygon(pt: Point2D, poly: Polygon2D, include_boundary: bool = True) -> bool:
    """射线法判断点是否在多边形内。"""
    x, y = pt
    n = len(poly)
    inside = False
    for i in range(n):
        a = poly[i]
        b = poly[(i + 1) % n]
        if _point_on_segment(pt, a, b):
            return include_boundary
        x1, y1 = a
        x2, y2 = b
        if (y1 > y) != (y2 > y):
            x_int = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_int:
                inside = not inside
    return inside


def _orient(a: Point2D, b: Point2D, c: Point2D) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments_intersect(a: Point2D, b: Point2D, c: Point2D, d: Point2D, eps: float = 1e-9) -> bool:
    o1 = _orient(a, b, c)
    o2 = _orient(a, b, d)
    o3 = _orient(c, d, a)
    o4 = _orient(c, d, b)
    if (o1 > eps and o2 < -eps or o1 < -eps and o2 > eps) and (
        o3 > eps and o4 < -eps or o3 < -eps and o4 > eps
    ):
        return True
    if abs(o1) <= eps and _point_on_segment(c, a, b, eps):
        return True
    if abs(o2) <= eps and _point_on_segment(d, a, b, eps):
        return True
    if abs(o3) <= eps and _point_on_segment(a, c, d, eps):
        return True
    if abs(o4) <= eps and _point_on_segment(b, c, d, eps):
        return True
    return False


def segment_intersects_polygon(a: Point2D, b: Point2D, poly: Polygon2D) -> bool:
    """判断闭线段 a->b 是否与闭多边形相交或落入其内部。"""
    if point_in_polygon(a, poly, include_boundary=True) or point_in_polygon(
        b, poly, include_boundary=True
    ):
        return True
    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
    if point_in_polygon(mid, poly, include_boundary=True):
        return True
    n = len(poly)
    for i in range(n):
        if _segments_intersect(a, b, poly[i], poly[(i + 1) % n]):
            return True
    return False


def segment_enters_convex_interior(a: Point2D, b: Point2D, poly: Polygon2D) -> bool:
    """用 Cyrus-Beck 半平面裁剪判断线段 a->b 是否严格穿入凸多边形内部（允许端点落在边界上向外走）。"""
    ccw = _ensure_ccw(poly)
    dx_seg = b[0] - a[0]
    dy_seg = b[1] - a[1]
    # 用 a + t(b-a) 表示线段。对凸多边形，每条边都限制了 t 的取值；
    # 逐边收紧 [0, 1]，没有一段足够长的重叠区间就不判为穿入。
    t_enter = 0.0
    t_exit = 1.0
    n = len(ccw)
    for i in range(n):
        e1 = ccw[i]
        e2 = ccw[(i + 1) % n]
        ex = e2[0] - e1[0]
        ey = e2[1] - e1[1]
        # CCW 半平面严格内侧条件：ex * (y - e1y) - ey * (x - e1x) > 0
        f0 = ex * (a[1] - e1[1]) - ey * (a[0] - e1[0])
        df = ex * dy_seg - ey * dx_seg
        edge_scale = max(1.0, hypot(ex, ey))
        if abs(df) <= 1e-12 * edge_scale:
            # 平行于该边且位于边上或外侧（非严格内侧）的线段绝不可能进入凸多边形内部
            if f0 <= 1e-9 * edge_scale:
                return False
        else:
            t_cross = -f0 / df
            if df > 0.0:
                if t_cross > t_enter:
                    t_enter = t_cross
            else:
                if t_cross < t_exit:
                    t_exit = t_cross
            if t_exit <= t_enter + 1e-7:
                return False
    return (t_exit - t_enter) > 1e-7


def _edge_clears_nfzs(
    a: Point2D,
    b: Point2D,
    raw_nfzs: tuple[Polygon2D, ...],
    buffered_nfzs: tuple[Polygon2D, ...],
    buffer_m: float,
) -> bool:
    for bnfz in buffered_nfzs:
        if segment_enters_convex_interior(a, b, bnfz):
            return False
    if buffer_m > 0.0:
        for rnfz in raw_nfzs:
            if segment_intersects_polygon(a, b, rnfz):
                return False
    else:
        for rnfz in raw_nfzs:
            if segment_enters_convex_interior(a, b, rnfz):
                return False
    return True


# 6.3 安全过渡：巡检段之间、出发和返航都用这一套可见性图绕行，不是 Theta*。
def _safe_route_between(
    start: Point2D,
    goal: Point2D,
    raw_nfzs: tuple[Polygon2D, ...],
    buffered_nfzs: tuple[Polygon2D, ...],
    detour_nfzs: tuple[Polygon2D, ...],
    buffer_m: float,
) -> list[Point2D] | None:
    """在两点间寻找避开禁飞区及安全缓冲内部的最短折线（局部可见性图 Dijkstra）。"""
    for rnfz in raw_nfzs:
        if point_in_polygon(start, rnfz, include_boundary=(buffer_m > 0.0)) or point_in_polygon(
            goal, rnfz, include_boundary=(buffer_m > 0.0)
        ):
            return None
    if dist(start, goal) <= 1e-9:
        return [start]
    if _edge_clears_nfzs(start, goal, raw_nfzs, buffered_nfzs, buffer_m):
        return [start, goal]

    def _search_visibility_graph(extra_polys: tuple[Polygon2D, ...]) -> list[Point2D] | None:
        nodes: list[Point2D] = [start, goal]
        for poly in extra_polys:
            nodes.extend(poly)

        n = len(nodes)
        adj: list[list[tuple[int, float]]] = [[] for _ in range(n)]
        for i in range(n):
            for j in range(i + 1, n):
                if _edge_clears_nfzs(nodes[i], nodes[j], raw_nfzs, buffered_nfzs, buffer_m):
                    w = dist(nodes[i], nodes[j])
                    adj[i].append((j, w))
                    adj[j].append((i, w))

        # Dijkstra 优先处理累计距离最小的点；到达终点后沿 parent 倒查，还原绕行路线。
        best = [inf] * n
        parent: list[int | None] = [None] * n
        best[0] = 0.0
        heap: list[tuple[float, int]] = [(0.0, 0)]
        while heap:
            cost, cur = heappop(heap)
            if cost > best[cur]:
                continue
            if cur == 1:
                break
            for nxt, w in adj[cur]:
                nc = cost + w
                if nc < best[nxt]:
                    best[nxt] = nc
                    parent[nxt] = cur
                    heappush(heap, (nc, nxt))

        if parent[1] is None:
            return None

        chain: list[Point2D] = []
        cur_idx: int | None = 1
        while cur_idx is not None:
            chain.append(nodes[cur_idx])
            cur_idx = parent[cur_idx]
        chain.reverse()
        return chain

    # 直飞被挡才建图：优先沿留有 +0.25 m 余量的外扩角点绕行；
    # 若多障碍形成 < 0.5 m 的极窄安全通道导致外扩角点受阻，再补入精确缓冲角点二次求路。
    route = _search_visibility_graph(detour_nfzs)
    if route is not None:
        return route
    return _search_visibility_graph((*detour_nfzs, *buffered_nfzs))


# 6.2 扫描线奇偶配对：交点从左到右表示进、出、再进、再出。
def _horizontal_scan_intervals(poly: Polygon2D, y: float) -> list[tuple[float, float]]:
    """半开边规则求水平扫描线 y 与多边形的交点区间列表。"""
    xs: list[float] = []
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        # 只计下端点、不计上端点，并跳过水平边，让交点可按进出顺序配对。
        if (y1 <= y < y2) or (y2 <= y < y1):
            t = (y - y1) / (y2 - y1)
            xs.append(x1 + t * (x2 - x1))
    xs.sort()
    intervals: list[tuple[float, float]] = []
    for i in range(0, len(xs) - 1, 2):
        if xs[i + 1] - xs[i] > 1e-6:
            intervals.append((xs[i], xs[i + 1]))
    return intervals


def _subtract_intervals(
    outer: list[tuple[float, float]], holes: list[tuple[float, float]]
) -> list[tuple[float, float]]:
    """一维区间差集：从外多边形扫描区间中扣除所有禁飞区区间。"""
    # 一维差集：例如从 [0, 100] 扣掉 [40, 60]，左右两段仍要巡检。
    current = list(outer)
    for h_start, h_end in holes:
        nxt: list[tuple[float, float]] = []
        for a, b in current:
            if h_end <= a or h_start >= b:
                nxt.append((a, b))
            else:
                if h_start > a + 1e-6:
                    nxt.append((a, h_start))
                if h_end < b - 1e-6:
                    nxt.append((h_end, b))
        current = nxt
    return current


def _point_to_segment_distance(p: Point2D, a: Point2D, b: Point2D) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    len_sq = dx * dx + dy * dy
    if len_sq == 0.0:
        return dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len_sq))
    return hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def _compute_coverage_ratio(
    polygon: Polygon2D,
    buffered_nfzs: tuple[Polygon2D, ...],
    sweep_segments: list[Segment2D],
    coverage_radius: float,
    sample_step: float = 3.0,
) -> float:
    """在可飞区域（外多边形扣除安全外扩禁飞区）上评估采样覆盖率。"""
    if not sweep_segments:
        return 0.0
    xs = [p[0] for p in polygon]
    ys = [p[1] for p in polygon]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)

    total = 0
    covered = 0
    y = y_min + sample_step * 0.5
    while y <= y_max:
        x = x_min + sample_step * 0.5
        while x <= x_max:
            pt = (x, y)
            if point_in_polygon(pt, polygon, include_boundary=False) and all(
                not point_in_polygon(pt, nfz, include_boundary=True)
                for nfz in buffered_nfzs
            ):
                total += 1
                for a, b in sweep_segments:
                    if _point_to_segment_distance(pt, a, b) <= coverage_radius:
                        covered += 1
                        break
            x += sample_step
        y += sample_step
    return covered / total if total > 0 else 1.0


def _count_turns(waypoints: list[Point2D], angle_threshold_deg: float = 20.0) -> int:
    turns = 0
    cos_thresh = cos(radians(angle_threshold_deg))
    for a, b, c in zip(waypoints, waypoints[1:], waypoints[2:]):
        d1 = dist(a, b)
        d2 = dist(b, c)
        if d1 <= 1e-6 or d2 <= 1e-6:
            continue
        dot = ((b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])) / (d1 * d2)
        dot = max(-1.0, min(1.0, dot))
        if dot < cos_thresh:
            turns += 1
    return turns


def _decompose_boustrophedon_cells(
    scan_rows: list[list[tuple[float, float, Segment2D]]],
) -> list[list[Segment2D]]:
    """按相邻扫描行 x 区间重叠与连通性突变（分裂/合并），显式分解为无障碍子单元。"""
    active: list[tuple[tuple[float, float], list[Segment2D]]] = []
    finished: list[list[Segment2D]] = []

    for row in scan_rows:
        if not row:
            for _, segs in active:
                finished.append(segs)
            active = []
            continue

        old_to_new: list[list[int]] = [[] for _ in active]
        new_to_old: list[list[int]] = [[] for _ in row]
        for i, ((ax0, ax1), _) in enumerate(active):
            for j, (bx0, bx1, _) in enumerate(row):
                if min(ax1, bx1) > max(ax0, bx0) + 1e-6:
                    old_to_new[i].append(j)
                    new_to_old[j].append(i)

        next_active: list[tuple[tuple[float, float], list[Segment2D]]] = []
        matched_new: set[int] = set()
        for i, (_, segs) in enumerate(active):
            if len(old_to_new[i]) == 1:
                j = old_to_new[i][0]
                if len(new_to_old[j]) == 1:
                    bx0, bx1, seg = row[j]
                    segs.append(seg)
                    next_active.append(((bx0, bx1), segs))
                    matched_new.add(j)
                    continue
            # 分裂、合并或终止：当前无障碍子单元结束
            finished.append(segs)

        for j, (bx0, bx1, seg) in enumerate(row):
            if j not in matched_new:
                next_active.append(((bx0, bx1), [seg]))

        active = next_active

    for _, segs in active:
        finished.append(segs)
    return finished


def _orient_cell_boustrophedon(
    raw_segs: list[Segment2D],
    *,
    start_from_end_row: bool,
    reverse_first_row: bool,
) -> list[Segment2D]:
    """给定子单元入口（首/末行及首行方向），生成严格奇偶交替的牛耕扫描段序列。"""
    ordered = list(reversed(raw_segs)) if start_from_end_row else list(raw_segs)
    result: list[Segment2D] = []
    flip = reverse_first_row
    for p0, p1 in ordered:
        result.append((p1, p0) if flip else (p0, p1))
        flip = not flip
    return result


def _assemble_cells_route(
    raw_cells: list[list[Segment2D]],
    first_reverse_row: bool,
    raw_nfzs: tuple[Polygon2D, ...],
    buffered_nfzs: tuple[Polygon2D, ...],
    detour_nfzs: tuple[Polygon2D, ...],
    buffer_m: float,
) -> tuple[list[BoustrophedonCell], list[Segment2D], list[Point2D], float, float]:
    """子单元内严格牛耕、子单元间按最近安全绕障入口串联全部无障碍子单元。"""
    if not raw_cells:
        return [], [], [], 0.0, 0.0

    remaining = list(raw_cells)
    first_raw = remaining.pop(0)
    first_oriented = _orient_cell_boustrophedon(
        first_raw, start_from_end_row=False, reverse_first_row=first_reverse_row
    )

    cells_out: list[BoustrophedonCell] = []
    sweep_segments_world: list[Segment2D] = []
    waypoints: list[Point2D] = []
    sweep_length = 0.0
    transition_length = 0.0

    def append_oriented_cell(cell_id: int, oriented: list[Segment2D], entry_bridge: list[Point2D] | None) -> None:
        nonlocal sweep_length, transition_length
        if entry_bridge is not None:
            transition_length += _polyline_length(entry_bridge)
            waypoints.extend(entry_bridge[1:])
        else:
            waypoints.append(oriented[0][0])

        for idx, (seg_start, seg_end) in enumerate(oriented):
            if idx > 0:
                inner_bridge = _safe_route_between(
                    waypoints[-1], seg_start, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m
                )
                if inner_bridge is None:
                    raise RuntimeError("No collision-free transition inside Boustrophedon cell")
                transition_length += _polyline_length(inner_bridge)
                waypoints.extend(inner_bridge[1:])
            waypoints.append(seg_end)
            sweep_segments_world.append((seg_start, seg_end))
            sweep_length += dist(seg_start, seg_end)

        cells_out.append(BoustrophedonCell(cell_id=cell_id, segments=tuple(oriented)))

    append_oriented_cell(1, first_oriented, entry_bridge=None)

    cell_id = 2
    while remaining:
        cur_pt = waypoints[-1]
        best_idx = -1
        best_oriented: list[Segment2D] = []
        best_bridge: list[Point2D] = []
        best_cost = inf

        for idx, raw_cell in enumerate(remaining):
            row_choices = (False,) if len(raw_cell) == 1 else (False, True)
            for start_end in row_choices:
                for rev_first in (False, True):
                    candidate = _orient_cell_boustrophedon(
                        raw_cell, start_from_end_row=start_end, reverse_first_row=rev_first
                    )
                    entry = candidate[0][0]
                    if dist(cur_pt, entry) >= best_cost:
                        continue
                    bridge = _safe_route_between(
                        cur_pt, entry, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m
                    )
                    if bridge is None:
                        continue
                    cost = _polyline_length(bridge)
                    if cost < best_cost:
                        best_cost = cost
                        best_idx = idx
                        best_oriented = candidate
                        best_bridge = bridge

        if best_idx < 0 or not best_bridge:
            raise RuntimeError("No collision-free transition between Boustrophedon cells")

        remaining.pop(best_idx)
        append_oriented_cell(cell_id, best_oriented, entry_bridge=best_bridge)
        cell_id += 1

    return cells_out, sweep_segments_world, waypoints, sweep_length, transition_length


def generate_cpp_path(
    polygon: Polygon2D,
    no_fly_zones: tuple[Polygon2D, ...] = (),
    *,
    swath_spacing: float = 12.0,
    heading_deg: float = 25.0,
    buffer_m: float = 2.0,
    footprint_m: float | None = None,
) -> CPPPlan:
    """按指定主航向角生成显式 Boustrophedon 单元分解与避障过渡的二维覆盖航线。"""
    if len(polygon) < 3:
        raise ValueError(f"polygon must contain at least 3 vertices, got {len(polygon)}")
    swath_spacing = _require_finite_float("swath_spacing", swath_spacing, gt=0.0)
    heading_deg = _require_finite_float("heading_deg", heading_deg)
    buffer_m = _require_finite_float("buffer_m", buffer_m, ge=0.0)
    if footprint_m is not None:
        footprint_m = _require_finite_float("footprint_m", footprint_m, gt=0.0)

    outer = _ensure_ccw(polygon)
    raw_nfzs = tuple(_ensure_ccw(z) for z in no_fly_zones)
    buffered_nfzs = tuple(inflate_convex_polygon(z, buffer_m) for z in raw_nfzs)
    detour_nfzs = tuple(inflate_convex_polygon(z, buffer_m + 0.25) for z in raw_nfzs)

    # 6.2 旋转降维：把地图反向旋转，让目标航向对齐 x 轴，裁剪水平线后再转回去。
    ang = radians(heading_deg)
    rot_outer = _rotate_polygon(outer, -ang)
    rot_buf_nfzs = tuple(_rotate_polygon(z, -ang) for z in buffered_nfzs)

    y_min = min(p[1] for p in rot_outer)
    y_max = max(p[1] for p in rot_outer)

    scan_ys: list[float] = []
    # 6.1 的边界起扫：从离边界半个间距处开始；窄地块在中间扫一条，远侧留白较大则补一条。
    y = y_min + swath_spacing * 0.5
    while y < y_max:
        scan_ys.append(y)
        y += swath_spacing
    if not scan_ys:
        scan_ys.append(0.5 * (y_min + y_max))
    elif y_max - scan_ys[-1] > swath_spacing * 0.5:
        scan_ys.append(y_max - swath_spacing * 0.25)

    # 6.2 严格区分外边界和障碍：分别求半开边交点区间后做一维差集，兼容贴边与多障碍重叠。
    scan_rows: list[list[tuple[float, float, Segment2D]]] = []
    for sy in scan_ys:
        outer_iv = _horizontal_scan_intervals(rot_outer, sy)
        if not outer_iv:
            scan_rows.append([])
            continue
        hole_ivs: list[tuple[float, float]] = []
        for nfz in rot_buf_nfzs:
            hole_ivs.extend(_horizontal_scan_intervals(nfz, sy))
        valid_ivs = _subtract_intervals(outer_iv, hole_ivs)
        row_entries: list[tuple[float, float, Segment2D]] = []
        for x_start, x_end in valid_ivs:
            p_start = _rotate_point((x_start, sy), ang)
            p_end = _rotate_point((x_end, sy), ang)
            row_entries.append((x_start, x_end, (p_start, p_end)))
        scan_rows.append(row_entries)

    # 6.3 显式 Boustrophedon 单元分解 + 单元内牛耕 + 单元间可见性图安全绕障过渡。
    raw_cells = _decompose_boustrophedon_cells(scan_rows)
    best_assembly: tuple[list[BoustrophedonCell], list[Segment2D], list[Point2D], float, float] | None = None
    best_key: tuple[float, int] | None = None
    for first_rev in (False, True):
        cand = _assemble_cells_route(
            raw_cells, first_rev, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m
        )
        cand_total = cand[3] + cand[4]
        cand_turns = _count_turns(cand[2])
        cand_key = (cand_total, cand_turns)
        if best_key is None or cand_key < best_key:
            best_key = cand_key
            best_assembly = cand

    assert best_assembly is not None
    cells_out, sweep_segments_world, waypoints, sweep_length, transition_length = best_assembly

    total_length = sweep_length + transition_length
    deadhead_ratio = transition_length / total_length if total_length > 0.0 else 0.0
    turn_count = _count_turns(waypoints)
    # 用网格抽样估算覆盖率：样点离任一巡检段不超过覆盖半径就算被覆盖，过渡段不计入。
    # 未提供相机幅宽时，用略大于半个航带间距的半径估算。
    cov_radius = (footprint_m * 0.5) if footprint_m is not None else (swath_spacing * 0.5 * 1.05)
    coverage_ratio = _compute_coverage_ratio(
        outer, buffered_nfzs, sweep_segments_world, coverage_radius=cov_radius
    )

    return CPPPlan(
        heading_deg=heading_deg,
        swath_spacing_m=swath_spacing,
        waypoints=tuple(waypoints),
        sweep_segments=tuple(sweep_segments_world),
        sweep_length_m=sweep_length,
        transition_length_m=transition_length,
        total_length_m=total_length,
        turn_count=turn_count,
        deadhead_ratio=deadhead_ratio,
        coverage_ratio=coverage_ratio,
        cells=tuple(cells_out),
    )


# 6.4 航向对比：以固定步长试扫 [0°, 180°)，可选加入每次转弯的等效距离惩罚。
def optimize_heading(
    polygon: Polygon2D,
    no_fly_zones: tuple[Polygon2D, ...] = (),
    *,
    swath_spacing: float = 12.0,
    angle_step_deg: float = 5.0,
    buffer_m: float = 2.0,
    footprint_m: float | None = None,
    turn_penalty_m: float = 0.0,
) -> HeadingSweepResult:
    """遍历 0°～180°（不含 180°）主航向角，寻找总航程与转弯综合最优的覆盖方向。"""
    angle_step_deg = _require_finite_float("angle_step_deg", angle_step_deg, gt=0.0, le=180.0)
    turn_penalty_m = _require_finite_float("turn_penalty_m", turn_penalty_m, ge=0.0)
    swath_spacing = _require_finite_float("swath_spacing", swath_spacing, gt=0.0)
    buffer_m = _require_finite_float("buffer_m", buffer_m, ge=0.0)
    if footprint_m is not None:
        footprint_m = _require_finite_float("footprint_m", footprint_m, gt=0.0)
    records: list[CPPPlan] = []
    angle = 0.0
    while angle < 180.0 - 1e-9:
        records.append(
            generate_cpp_path(
                polygon,
                no_fly_zones,
                swath_spacing=swath_spacing,
                heading_deg=angle,
                buffer_m=buffer_m,
                footprint_m=footprint_m,
            )
        )
        angle += angle_step_deg

    # turn_penalty_m=0 时按 (总长, 转弯数) 择优；>0 时将每次急转弯折算为等效巡航距离。
    def _score(r: CPPPlan) -> tuple[float, float, int]:
        return (r.total_length_m + turn_penalty_m * r.turn_count, r.total_length_m, r.turn_count)

    best = min(records, key=_score)
    worst = max(records, key=_score)
    return HeadingSweepResult(best=best, worst=worst, records=tuple(records))


def _polyline_length(pts: list[Point2D]) -> float:
    return sum(dist(a, b) for a, b in zip(pts, pts[1:]))


def _find_max_feasible_breakpoint(
    start_pt: Point2D,
    end_pt: Point2D,
    current_len: float,
    max_sortie_length_m: float,
    depot: Point2D,
    raw_nfzs: tuple[Polygon2D, ...],
    buffered_nfzs: tuple[Polygon2D, ...],
    detour_nfzs: tuple[Polygon2D, ...],
    buffer_m: float,
    *,
    iterations: int = 28,
) -> tuple[float, Point2D, list[Point2D]] | None:
    """在无障直线段 start_pt->end_pt 上二分求解满足返航预算的最大推进比例 t* 与断点。"""
    seg_len = dist(start_pt, end_pt)
    if seg_len <= 1e-9:
        return None

    ret0 = _safe_route_between(start_pt, depot, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m)
    if ret0 is None or current_len + _polyline_length(ret0) > max_sortie_length_m + 1e-9:
        return None

    # 由最短无障路径三角不等式，f(t) = current_len + t*seg_len + L_safe(P(t)->depot) 单调非减，
    # 因此二分搜索全局收敛到满足预算的最大推进断点。
    dx = end_pt[0] - start_pt[0]
    dy = end_pt[1] - start_pt[1]
    lo = 0.0
    hi = 1.0
    best_t = 0.0
    best_pt = start_pt
    best_ret = ret0

    for _ in range(iterations):
        mid = 0.5 * (lo + hi)
        cand_pt = (start_pt[0] + mid * dx, start_pt[1] + mid * dy)
        cand_ret = _safe_route_between(
            cand_pt, depot, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m
        )
        if (
            cand_ret is not None
            and current_len + mid * seg_len + _polyline_length(cand_ret)
            <= max_sortie_length_m + 1e-9
        ):
            lo = mid
            best_t = mid
            best_pt = cand_pt
            best_ret = cand_ret
        else:
            hi = mid

    return best_t, best_pt, best_ret


# 6.5 闭合架次：沿同一条任务路线前瞻预算；装不下整条长航带时按剩余预算二分插出精确断点。
def split_cpp_into_sorties(
    waypoints: tuple[Point2D, ...] | list[Point2D],
    *,
    depot: Point2D = DEPOT,
    max_sortie_length_m: float = 950.0,
    no_fly_zones: tuple[Polygon2D, ...] = (),
    buffer_m: float = 2.0,
) -> SortieSplitResult:
    """按单架次最大航程切分覆盖航线，每架次从 depot 出发并在长航带内精确插值断点返航。"""
    max_sortie_length_m = _require_finite_float("max_sortie_length_m", max_sortie_length_m, gt=0.0)
    buffer_m = _require_finite_float("buffer_m", buffer_m, ge=0.0)
    pts = list(waypoints)
    if not pts:
        return SortieSplitResult(True, "", max_sortie_length_m, (), 0.0, ())

    raw_nfzs = tuple(_ensure_ccw(z) for z in no_fly_zones)
    buffered_nfzs = tuple(inflate_convex_polygon(z, buffer_m) for z in raw_nfzs)
    detour_nfzs = tuple(inflate_convex_polygon(z, buffer_m + 0.25) for z in raw_nfzs)

    # 校验起降点本身不在禁飞区内
    for rnfz in raw_nfzs:
        if point_in_polygon(depot, rnfz, include_boundary=(buffer_m > 0.0)):
            return SortieSplitResult(
                feasible=False,
                reason=f"Depot {depot} lies inside a no-fly zone",
                max_sortie_length_m=max_sortie_length_m,
                sorties=(),
                total_length_m=0.0,
                breakpoints=(),
            )

    # 预检：任意单个航点往返起降点必须可达且不超单架次上限
    for idx, wp in enumerate(pts):
        out_leg = _safe_route_between(depot, wp, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m)
        back_leg = _safe_route_between(wp, depot, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m)
        if out_leg is None or back_leg is None:
            return SortieSplitResult(
                feasible=False,
                reason=f"Waypoint #{idx} {wp} cannot connect safely to depot {depot}",
                max_sortie_length_m=max_sortie_length_m,
                sorties=(),
                total_length_m=0.0,
                breakpoints=(),
            )
        min_rt = _polyline_length(out_leg) + _polyline_length(back_leg)
        if min_rt > max_sortie_length_m + 1e-9:
            return SortieSplitResult(
                feasible=False,
                reason=(
                    f"Waypoint #{idx} {wp} requires minimum round-trip {min_rt:.1f} m, "
                    f"exceeding max_sortie_length_m={max_sortie_length_m:.1f} m"
                ),
                max_sortie_length_m=max_sortie_length_m,
                sorties=(),
                total_length_m=0.0,
                breakpoints=(),
            )

    if len(pts) == 1:
        out_leg = _safe_route_between(depot, pts[0], raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m)
        back_leg = _safe_route_between(pts[0], depot, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m)
        assert out_leg is not None and back_leg is not None
        chain = [*out_leg, *back_leg[1:]]
        length = _polyline_length(chain)
        return SortieSplitResult(
            True, "", max_sortie_length_m, (CPPSortie(1, tuple(chain), length),), length, ()
        )

    # 逐边切分：若整条边装不下，则先展开绕障折线为原子直线段，再二分求精确返航断点。
    sorties: list[CPPSortie] = []
    breakpoints: list[Point2D] = []
    work_pts = list(pts)
    cursor = 0
    sortie_id = 1
    min_fragment_m = 1.0
    min_progress_m = 0.5

    while cursor < len(work_pts) - 1:
        outbound = _safe_route_between(
            depot, work_pts[cursor], raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m
        )
        if outbound is None:
            return SortieSplitResult(
                False,
                f"Cannot route safely from depot to {work_pts[cursor]}",
                max_sortie_length_m,
                (),
                0.0,
                (),
            )
        current_chain = list(outbound)
        current_len = _polyline_length(current_chain)
        last = cursor

        while last + 1 < len(work_pts):
            step_leg = _safe_route_between(
                current_chain[-1], work_pts[last + 1], raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m
            )
            ret_leg = _safe_route_between(
                work_pts[last + 1], depot, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m
            )
            if step_leg is None or ret_leg is None:
                return SortieSplitResult(
                    False,
                    f"Cannot route safely along edge {work_pts[last]} -> {work_pts[last + 1]}",
                    max_sortie_length_m,
                    (),
                    0.0,
                    (),
                )
            step_len = _polyline_length(step_leg)
            ret_len = _polyline_length(ret_leg)
            # 不光要飞得到下一个航点，还要留够从那里绕障返航的距离。
            if current_len + step_len + ret_len <= max_sortie_length_m + 1e-9:
                current_chain.extend(step_leg[1:])
                current_len += step_len
                last += 1
                continue

            # 若该任务边本身需绕障拆成多段折线，先展开进 work_pts 再按原子直线段精切。
            if len(step_leg) > 2:
                work_pts[last + 1 : last + 1] = step_leg[1:-1]
                continue

            # 单条无障直线段装不下整段：按剩余预算二分插出精确断点。
            edge_a = current_chain[-1]
            edge_b = work_pts[last + 1]
            seg_len = dist(edge_a, edge_b)
            bp_info = _find_max_feasible_breakpoint(
                edge_a,
                edge_b,
                current_len,
                max_sortie_length_m,
                depot,
                raw_nfzs,
                buffered_nfzs,
                detour_nfzs,
                buffer_m,
            )
            if bp_info is not None:
                best_t, best_pt, _ = bp_info
                advance = best_t * seg_len
                remain = (1.0 - best_t) * seg_len
                if last > cursor:
                    # 仅当推进距离和剩余段都足够显著时插入航带内断点，避免极短碎片。
                    if advance >= min_fragment_m and remain >= min_fragment_m:
                        work_pts.insert(last + 1, best_pt)
                        current_chain.append(best_pt)
                        current_len += advance
                        breakpoints.append(best_pt)
                        last += 1
                else:
                    # 当首条边仅以极微小量超预算导致 best_t 贴近 1.0 时，略微回退切点，
                    # 确保断点和终点严格分离且推进有效，避免假不可行。
                    cut_t = best_t
                    if remain <= 1e-4 and seg_len > 2e-3:
                        cut_t = min(best_t, max(0.5 * best_t, 1.0 - 1e-3 / seg_len))
                    cut_advance = cut_t * seg_len
                    cut_remain = (1.0 - cut_t) * seg_len
                    effective_min_prog = min(min_progress_m, 0.25 * seg_len)
                    if cut_advance >= max(1e-4, effective_min_prog) and cut_remain > 1e-6:
                        cut_pt = (
                            edge_a[0] + cut_t * (edge_b[0] - edge_a[0]),
                            edge_a[1] + cut_t * (edge_b[1] - edge_a[1]),
                        )
                        work_pts.insert(last + 1, cut_pt)
                        current_chain.append(cut_pt)
                        current_len += cut_advance
                        breakpoints.append(cut_pt)
                        last += 1
            break

        if last == cursor:
            a, b = work_pts[cursor], work_pts[cursor + 1]
            return SortieSplitResult(
                feasible=False,
                reason=(
                    f"Edge {a}->{b} cannot make progress inside "
                    f"max_sortie_length_m={max_sortie_length_m:.1f} m"
                ),
                max_sortie_length_m=max_sortie_length_m,
                sorties=(),
                total_length_m=0.0,
                breakpoints=(),
            )

        ret_final = _safe_route_between(
            current_chain[-1], depot, raw_nfzs, buffered_nfzs, detour_nfzs, buffer_m
        )
        assert ret_final is not None
        current_chain.extend(ret_final[1:])
        total_sortie_len = _polyline_length(current_chain)
        sorties.append(
            CPPSortie(
                sortie_id=sortie_id,
                waypoints=tuple(current_chain),
                length_m=total_sortie_len,
            )
        )
        sortie_id += 1
        # 下一架次从同一任务航点或精确断点接续，零漏扫。
        cursor = last

    return SortieSplitResult(
        feasible=True,
        reason="",
        max_sortie_length_m=max_sortie_length_m,
        sorties=tuple(sorties),
        total_length_m=sum(s.length_m for s in sorties),
        breakpoints=tuple(breakpoints),
    )


def plot_cpp_overview(
    output: Path | None = None,
    *,
    swath_spacing: float = 12.0,
    max_sortie_length_m: float = 950.0,
    footprint_m: float | None = None,
    turn_penalty_m: float = 0.0,
) -> None:
    """绘制三联图：主航向角优化曲线、最优/最差航向与子单元分解、多架次断点切分闭合航线。"""
    swath_spacing = _require_finite_float("swath_spacing", swath_spacing, gt=0.0)
    max_sortie_length_m = _require_finite_float("max_sortie_length_m", max_sortie_length_m, gt=0.0)
    turn_penalty_m = _require_finite_float("turn_penalty_m", turn_penalty_m, ge=0.0)
    if footprint_m is not None:
        footprint_m = _require_finite_float("footprint_m", footprint_m, gt=0.0)
    import matplotlib

    if output:
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt
    from matplotlib.patches import Polygon as MplPolygon

    sweep = optimize_heading(
        PV_POLYGON,
        NO_FLY_ZONES,
        swath_spacing=swath_spacing,
        angle_step_deg=5.0,
        buffer_m=2.0,
        footprint_m=footprint_m,
        turn_penalty_m=turn_penalty_m,
    )
    split = split_cpp_into_sorties(
        sweep.best.waypoints,
        depot=DEPOT,
        max_sortie_length_m=max_sortie_length_m,
        no_fly_zones=NO_FLY_ZONES,
        buffer_m=2.0,
    )

    print("=== Week 3 PV 2D CPP Heading Optimization & Sortie Split ===")
    fp_info = f" | Footprint: {footprint_m:.1f} m" if footprint_m is not None else ""
    tp_info = f" | Turn penalty: {turn_penalty_m:.1f} m/turn" if turn_penalty_m > 0.0 else ""
    print(f"Swath spacing  : {swath_spacing:.2f} m{fp_info} | NFZ buffer: 2.0 m{tp_info}")
    print(
        f"Best heading   : {sweep.best.heading_deg:.0f} deg | cells={len(sweep.best.cells)} | "
        f"total={sweep.best.total_length_m:.1f} m "
        f"(sweep={sweep.best.sweep_length_m:.1f} m, deadhead={sweep.best.deadhead_ratio*100:.1f}%) | "
        f"turns={sweep.best.turn_count} | coverage={sweep.best.coverage_ratio*100:.1f}%"
    )
    print(
        f"Worst heading  : {sweep.worst.heading_deg:.0f} deg | total={sweep.worst.total_length_m:.1f} m "
        f"(deadhead={sweep.worst.deadhead_ratio*100:.1f}%) | turns={sweep.worst.turn_count}"
    )
    print(
        f"Sortie split   : feasible={split.feasible} | max={max_sortie_length_m:.0f} m | "
        f"sorties={len(split.sorties)} | breakpoints={len(split.breakpoints)} | "
        f"total_with_depot={split.total_length_m:.1f} m"
    )
    for s in split.sorties:
        print(f"  Sortie {s.sortie_id}: {len(s.waypoints)} waypoints, {s.length_m:.1f} m / {max_sortie_length_m:.0f} m")

    fig, (ax_ang, ax_cmp, ax_sor) = plt.subplots(1, 3, figsize=(16.2, 5.5), layout="constrained")

    # 左图：0~175° 主航向角优化曲线
    angles = [r.heading_deg for r in sweep.records]
    totals = [r.total_length_m for r in sweep.records]
    turns = [r.turn_count for r in sweep.records]

    l1 = ax_ang.plot(angles, totals, "-o", color="#2563eb", markersize=3.5, linewidth=1.8, label="Total length (m)")
    ax_ang.axvline(sweep.best.heading_deg, color="#059669", linestyle="--", linewidth=1.3, label=f"Best {sweep.best.heading_deg:.0f}°")
    ax_ang.axvline(sweep.worst.heading_deg, color="#dc2626", linestyle=":", linewidth=1.3, label=f"Worst {sweep.worst.heading_deg:.0f}°")
    ax_ang.set(xlabel="Sweep heading angle (deg)", ylabel="Total length (m)", title="Heading Angle Sweep (0°–175°)")
    ax_ang.grid(True, color="#e2e8f0", linewidth=0.7)

    ax_turn = ax_ang.twinx()
    l2 = ax_turn.plot(angles, turns, "--", color="#f59e0b", linewidth=1.5, label="Turn count")
    ax_turn.set_ylabel("Turn count", color="#b45309")
    lines = l1 + l2
    labels = [ln.get_label() for ln in lines]
    ax_ang.legend(
        lines,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.14),
        ncols=2,
        frameon=False,
        fontsize=8.5,
    )

    def draw_field(ax):
        ax.add_patch(MplPolygon(PV_POLYGON, closed=True, facecolor="#eff6ff", edgecolor="#1e3a8a", linewidth=1.6))
        for nfz in NO_FLY_ZONES:
            buf = inflate_convex_polygon(nfz, 2.0)
            ax.add_patch(MplPolygon(buf, closed=True, facecolor="#fee2e2", edgecolor="#ef4444", linestyle="--", linewidth=1.0, alpha=0.55))
            ax.add_patch(MplPolygon(nfz, closed=True, facecolor="#991b1b", edgecolor="#7f1d1d", linewidth=1.2, alpha=0.85))
        ax.set_aspect("equal", adjustable="box")
        ax.set(xlabel="X (m)", ylabel="Y (m)")
        ax.grid(True, color="#e2e8f0", linewidth=0.6)

    # 中图：最优航向（含 Boustrophedon 子单元标注）vs 最差航向对比
    draw_field(ax_cmp)
    ax_cmp.plot(
        [p[0] for p in sweep.worst.waypoints],
        [p[1] for p in sweep.worst.waypoints],
        color="#ef4444",
        linewidth=1.1,
        alpha=0.32,
        linestyle="--",
        label=f"Worst {sweep.worst.heading_deg:.0f}° ({sweep.worst.total_length_m:.0f}m, {sweep.worst.turn_count} turns)",
    )
    ax_cmp.plot(
        [p[0] for p in sweep.best.waypoints],
        [p[1] for p in sweep.best.waypoints],
        color="#059669",
        linewidth=2.0,
        label=f"Best {sweep.best.heading_deg:.0f}° ({sweep.best.total_length_m:.0f}m, {sweep.best.turn_count} turns, {len(sweep.best.cells)} cells)",
    )
    for cell in sweep.best.cells:
        pts_cell = [p for seg in cell.segments for p in seg]
        cx = sum(p[0] for p in pts_cell) / len(pts_cell)
        cy = sum(p[1] for p in pts_cell) / len(pts_cell)
        ax_cmp.text(
            cx,
            cy,
            f"C{cell.cell_id}",
            ha="center",
            va="center",
            fontsize=8.5,
            fontweight="bold",
            color="#065f46",
            bbox={"boxstyle": "round,pad=0.22", "facecolor": "#ecfdf5", "edgecolor": "#059669", "alpha": 0.9},
            zorder=7,
        )
    ax_cmp.set_title(f"Best vs Worst & Cells (cov={sweep.best.coverage_ratio*100:.1f}%)")
    ax_cmp.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncols=1, frameon=False, fontsize=8.2)

    # 右图：多架次闭合切分结果（含紫色精确断点标注）
    draw_field(ax_sor)
    palette = ["#2563eb", "#ea580c", "#059669", "#7c3aed", "#db2777"]
    for idx, s in enumerate(split.sorties):
        col = palette[idx % len(palette)]
        ax_sor.plot(
            [p[0] for p in s.waypoints],
            [p[1] for p in s.waypoints],
            color=col,
            linewidth=2.0,
            alpha=0.9,
            label=f"Sortie {s.sortie_id}: {s.length_m:.0f} m",
        )
    if split.breakpoints:
        ax_sor.scatter(
            [p[0] for p in split.breakpoints],
            [p[1] for p in split.breakpoints],
            marker="D",
            s=48,
            color="#9333ea",
            edgecolors="#ffffff",
            linewidths=0.9,
            zorder=8,
            label=f"Breakpoint ({len(split.breakpoints)})",
        )
    ax_sor.plot(DEPOT[0], DEPOT[1], "o", color="#16a34a", markersize=9, zorder=6, label="Depot (0, 0)")
    ax_sor.set_title(f"Multi-Sortie Split (max={max_sortie_length_m:.0f} m, {len(split.sorties)} sorties)")
    ax_sor.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncols=2, frameon=False, fontsize=8.2)

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=160)
        plt.close(fig)
        print(f"Saved CPP overview figure to {output}")
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spacing", type=float, default=None, help="Swath spacing in meters (default 12.0 when camera args are omitted).")
    parser.add_argument("--altitude", type=float, default=None, help="Flight altitude AGL in meters (used with --hfov and --side-overlap).")
    parser.add_argument("--hfov", type=float, default=None, help="Camera horizontal FOV in degrees (used with --altitude and --side-overlap).")
    parser.add_argument("--side-overlap", type=float, default=None, help="Side overlap ratio in [0, 1) (used with --altitude and --hfov).")
    parser.add_argument("--turn-penalty", type=float, default=0.0, help="Equivalent distance penalty (m) per turn during heading selection.")
    parser.add_argument("--max-sortie", type=float, default=950.0, help="Max length per sortie in meters.")
    parser.add_argument("--save", type=Path, metavar="OUTPUT.png", help="Export CPP overview figure as PNG.")
    args = parser.parse_args()
    swath_spacing, footprint_m = resolve_swath_params(
        spacing=args.spacing,
        altitude_m=args.altitude,
        hfov_deg=args.hfov,
        side_overlap=args.side_overlap,
    )
    plot_cpp_overview(
        args.save,
        swath_spacing=swath_spacing,
        max_sortie_length_m=args.max_sortie,
        footprint_m=footprint_m,
        turn_penalty_m=args.turn_penalty,
    )


if __name__ == "__main__":
    main()
