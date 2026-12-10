"""纯标准库实现三次样条 / 三次 B 样条轨迹平滑与连续曲线净空检查。

路径搜索（A*、Theta*、RRT*）给出的往往是折线航点，无人机实际飞行时需要
连续平滑的曲线，但平滑过程会改变路径几何，可能产生两类安全隐患：
1. 自然三次样条（Natural Cubic Spline）：强制穿过每个航点，在 90° 急转角处
   容易出现「过冲（overshoot）」，向外甩出并撞入障碍物。
2. 三次 B 样条（Clamped Cubic B-Spline）：落在控制多边形凸包内、无剧烈过冲，
   但会向内「切角（corner cutting）」，若拐角紧贴障碍物仍可能侵占安全净空。

因此必须对平滑后的连续曲线做严格的净空与碰撞检测：本模块对曲线密集采样，
并同时检查每个采样点以及每段微弦（segment-to-AABB 精确距离），确保不会因
采样间隔而漏检障碍物尖角；对于净空不足的 B 样条，通过中点加密控制多边形
向原始安全折线收拢，恢复所需安全裕度。

在项目根目录运行：
    python -B -m week02.smoothing.smooth_path
    python -B -m week02.smoothing.smooth_path --save week02/outputs/smoothing_clearance.png
"""

import argparse
from dataclasses import dataclass
from math import dist, inf
from pathlib import Path

from week02.benchmark_map import (
    BENCHMARK_GRID,
    GOAL,
    RESOLUTION,
    START,
    path_length,
    point_clearance,
    segment_clearance,
)


Point = tuple[float, float]


@dataclass(frozen=True)
class ClearanceReport:
    """连续曲线的碰撞与安全净空检测报告。"""

    is_collision_free: bool
    meets_safety_margin: bool
    min_clearance_m: float
    worst_point: Point | None
    worst_index: int | None
    collision_indices: tuple[int, ...]
    margin_violation_indices: tuple[int, ...]
    arc_lengths: tuple[float, ...]
    clearances: tuple[float, ...]
    curve_length_m: float


def _deduplicate(waypoints: list[tuple[float, float]], eps: float = 1e-9) -> list[Point]:
    """去除相邻重合的航点并转为浮点二元组。"""
    cleaned: list[Point] = []
    for pt in waypoints:
        p = (float(pt[0]), float(pt[1]))
        if not cleaned or dist(cleaned[-1], p) > eps:
            cleaned.append(p)
    return cleaned


def simplify_collinear(
    waypoints: list[tuple[float, float]], eps: float = 1e-9
) -> list[Point]:
    """移除折线直段上多余的共线中间点，严格保留原始几何折线形状。"""
    pts = _deduplicate(waypoints, eps=eps)
    if len(pts) <= 2:
        return pts

    simplified: list[Point] = [pts[0]]
    for mid, nxt in zip(pts[1:-1], pts[2:]):
        prev = simplified[-1]
        v1r, v1c = mid[0] - prev[0], mid[1] - prev[1]
        v2r, v2c = nxt[0] - mid[0], nxt[1] - mid[1]
        cross = abs(v1r * v2c - v1c * v2r)
        dot = v1r * v2r + v1c * v2c
        scale = dist(prev, mid) * dist(mid, nxt)
        if cross <= eps * scale and dot >= 0.0:
            continue
        simplified.append(mid)
    simplified.append(pts[-1])
    return simplified


def _solve_natural_cubic_1d(t_vals: list[float], y_vals: list[float]) -> list[float]:
    """用追赶法（Thomas algorithm）求解一维自然三次样条的节点二阶导 M。"""
    n = len(t_vals)
    if n <= 2:
        return [0.0] * n

    h = [t_vals[i + 1] - t_vals[i] for i in range(n - 1)]
    m = n - 2
    lower = [0.0] * m
    diag = [0.0] * m
    upper = [0.0] * m
    rhs = [0.0] * m

    for i in range(m):
        hi_prev = h[i]
        hi_next = h[i + 1]
        lower[i] = hi_prev if i > 0 else 0.0
        diag[i] = 2.0 * (hi_prev + hi_next)
        upper[i] = hi_next if i < m - 1 else 0.0
        rhs[i] = 6.0 * (
            (y_vals[i + 2] - y_vals[i + 1]) / hi_next
            - (y_vals[i + 1] - y_vals[i]) / hi_prev
        )

    # 前向消元
    for i in range(1, m):
        factor = lower[i] / diag[i - 1]
        diag[i] -= factor * upper[i - 1]
        rhs[i] -= factor * rhs[i - 1]

    # 回代求解内部节点二阶导
    interior = [0.0] * m
    interior[-1] = rhs[-1] / diag[-1]
    for i in range(m - 2, -1, -1):
        interior[i] = (rhs[i] - upper[i] * interior[i + 1]) / diag[i]

    return [0.0, *interior, 0.0]


def _eval_cubic_segment(
    t: float, t0: float, t1: float, y0: float, y1: float, m0: float, m1: float
) -> float:
    h = t1 - t0
    u = t - t0
    v = t1 - t
    return (
        (m0 * v * v * v + m1 * u * u * u) / (6.0 * h)
        + (y0 / h - m0 * h / 6.0) * v
        + (y1 / h - m1 * h / 6.0) * u
    )


def natural_cubic_spline(
    waypoints: list[tuple[float, float]], samples_per_segment: int = 20
) -> list[Point]:
    """按弦长参数化生成自然三次样条（严格经过所有去重后的航点）。"""
    pts = _deduplicate(waypoints)
    if len(pts) <= 1:
        return pts

    steps = max(1, samples_per_segment)
    t_vals = [0.0]
    for a, b in zip(pts, pts[1:]):
        t_vals.append(t_vals[-1] + dist(a, b))

    rows = [p[0] for p in pts]
    cols = [p[1] for p in pts]
    mr = _solve_natural_cubic_1d(t_vals, rows)
    mc = _solve_natural_cubic_1d(t_vals, cols)

    curve: list[Point] = []
    for seg_idx in range(len(pts) - 1):
        t0, t1 = t_vals[seg_idx], t_vals[seg_idx + 1]
        for k in range(steps):
            frac = k / steps
            t = t0 + frac * (t1 - t0)
            r = _eval_cubic_segment(t, t0, t1, rows[seg_idx], rows[seg_idx + 1], mr[seg_idx], mr[seg_idx + 1])
            c = _eval_cubic_segment(t, t0, t1, cols[seg_idx], cols[seg_idx + 1], mc[seg_idx], mc[seg_idx + 1])
            curve.append((r, c))
    curve.append(pts[-1])
    return curve


def _de_boor(
    k: int, u: float, knots: list[float], ctrl: list[Point], degree: int
) -> Point:
    """De Boor 递推计算单参数点 u 处的 B 样条曲线坐标。"""
    d = [ctrl[j + k - degree] for j in range(degree + 1)]
    for r in range(1, degree + 1):
        for j in range(degree, r - 1, -1):
            denom = knots[j + 1 + k - r] - knots[j + k - degree]
            alpha = 0.0 if denom == 0.0 else (u - knots[j + k - degree]) / denom
            left = d[j - 1]
            right = d[j]
            d[j] = (
                (1.0 - alpha) * left[0] + alpha * right[0],
                (1.0 - alpha) * left[1] + alpha * right[1],
            )
    return d[degree]


def clamped_cubic_bspline(
    waypoints: list[tuple[float, float]], num_samples: int = 240
) -> list[Point]:
    """生成首尾贴合（clamped）均匀三次 B 样条曲线（航点数不足 4 时自动降阶）。"""
    ctrl = _deduplicate(waypoints)
    n = len(ctrl)
    samples = max(2, num_samples)
    if n == 0:
        return []
    if n == 1:
        return [ctrl[0]] * samples

    degree = min(3, n - 1)
    interior_count = n - degree - 1
    knots = (
        [0.0] * (degree + 1)
        + [(i + 1) / (interior_count + 1) for i in range(interior_count)]
        + [1.0] * (degree + 1)
    )

    curve: list[Point] = []
    for idx in range(samples):
        if idx == 0:
            curve.append(ctrl[0])
            continue
        if idx == samples - 1:
            curve.append(ctrl[-1])
            continue
        u = idx / (samples - 1)
        # 寻找满足 knots[k] <= u < knots[k+1] 的节点区间 k
        k = degree
        while k < n - 1 and knots[k + 1] <= u:
            k += 1
        curve.append(_de_boor(k, u, knots, ctrl, degree))
    return curve


def check_curve_clearance(
    curve: list[tuple[float, float]],
    grid: tuple[str, ...],
    resolution: float = RESOLUTION,
    safety_margin: float = 0.25,
) -> ClearanceReport:
    """对连续曲线逐点并逐微弦检测净空与碰撞，防止漏检障碍尖角。"""
    if not curve:
        return ClearanceReport(
            is_collision_free=True,
            meets_safety_margin=True,
            min_clearance_m=inf,
            worst_point=None,
            worst_index=None,
            collision_indices=(),
            margin_violation_indices=(),
            arc_lengths=(),
            clearances=(),
            curve_length_m=0.0,
        )

    pts = [(float(p[0]), float(p[1])) for p in curve]
    arc_lengths = [0.0]
    for a, b in zip(pts, pts[1:]):
        arc_lengths.append(arc_lengths[-1] + dist(a, b) * resolution)

    pt_clear = [point_clearance(p, grid, resolution=resolution) for p in pts]
    seg_clear = [
        segment_clearance(a, b, grid, resolution=resolution)
        for a, b in zip(pts, pts[1:])
    ]

    effective: list[float] = []
    for i, c_pt in enumerate(pt_clear):
        c_eff = c_pt
        if i > 0 and seg_clear[i - 1] < c_eff:
            c_eff = seg_clear[i - 1]
        if i < len(seg_clear) and seg_clear[i] < c_eff:
            c_eff = seg_clear[i]
        effective.append(c_eff)

    min_idx = min(range(len(effective)), key=lambda i: effective[i])
    min_val = effective[min_idx]
    collisions = tuple(i for i, val in enumerate(effective) if val <= 0.0)
    violations = tuple(
        i for i, val in enumerate(effective) if 0.0 < val < safety_margin
    )

    return ClearanceReport(
        is_collision_free=min_val > 0.0,
        meets_safety_margin=min_val >= safety_margin,
        min_clearance_m=min_val,
        worst_point=pts[min_idx],
        worst_index=min_idx,
        collision_indices=collisions,
        margin_violation_indices=violations,
        arc_lengths=tuple(arc_lengths),
        clearances=tuple(effective),
        curve_length_m=arc_lengths[-1],
    )


def _subdivide_polyline(ctrl: list[Point]) -> list[Point]:
    """在每段控制多边形中点插入新控制点，使 B 样条向原始折线安全收拢。"""
    if len(ctrl) < 2:
        return ctrl
    refined: list[Point] = [ctrl[0]]
    for a, b in zip(ctrl, ctrl[1:]):
        refined.append(((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5))
        refined.append(b)
    return refined


def safe_clamped_bspline(
    waypoints: list[tuple[float, float]],
    grid: tuple[str, ...],
    *,
    safety_margin: float = 0.25,
    resolution: float = RESOLUTION,
    max_subdivisions: int = 4,
    num_samples: int = 240,
) -> tuple[list[Point], ClearanceReport, int]:
    """生成三次 B 样条；若净空不达标则迭代中点加密控制点，直至满足安全净空或达上限。"""
    ctrl = _deduplicate(waypoints)
    for subdiv in range(max_subdivisions + 1):
        curve = clamped_cubic_bspline(ctrl, num_samples=num_samples)
        report = check_curve_clearance(
            curve, grid, resolution=resolution, safety_margin=safety_margin
        )
        if report.meets_safety_margin or subdiv == max_subdivisions:
            return curve, report, subdiv
        ctrl = _subdivide_polyline(ctrl)
    raise AssertionError("unreachable")


def _print_clearance_table(title: str, rows: list[tuple[str, ClearanceReport]], safety_margin: float) -> None:
    print(f"\n=== {title} (safety_margin={safety_margin:.2f} m) ===")
    print(f"{'Curve':<28} {'Length(m)':>10} {'MinClr(m)':>10} {'CollisionFree':>14} {'SafeMargin':>11}")
    print("-" * 78)
    for name, rep in rows:
        print(
            f"{name:<28} {rep.curve_length_m:>10.2f} {rep.min_clearance_m:>10.3f} "
            f"{'YES' if rep.is_collision_free else 'NO':>14} "
            f"{'YES' if rep.meets_safety_margin else 'NO':>11}"
        )


def show_smoothing(output: Path | None, safety_margin: float = 0.25) -> None:
    """绘制原始折线与平滑曲线对比图及沿弧长净空剖面图。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Circle
    from matplotlib.ticker import MultipleLocator

    from week01.astar.animate_astar import search as astar_search
    from week02.rrt_star.animate_rrt_star import search as rrt_star_search

    grid = BENCHMARK_GRID
    astar_raw, _ = astar_search(grid, START, GOAL)
    assert astar_raw is not None
    raw_waypoints = simplify_collinear(astar_raw)

    raw_report = check_curve_clearance(raw_waypoints, grid, safety_margin=safety_margin)
    cubic_curve = natural_cubic_spline(raw_waypoints, samples_per_segment=30)
    cubic_report = check_curve_clearance(cubic_curve, grid, safety_margin=safety_margin)
    bspline_curve = clamped_cubic_bspline(raw_waypoints, num_samples=260)
    bspline_report = check_curve_clearance(bspline_curve, grid, safety_margin=safety_margin)
    safe_curve, safe_report, subdivs = safe_clamped_bspline(
        raw_waypoints, grid, safety_margin=safety_margin, max_subdivisions=4, num_samples=260
    )

    _print_clearance_table(
        "A* Simplified Polyline Smoothing",
        [
            ("Raw A* polyline", raw_report),
            ("Natural cubic spline", cubic_report),
            ("Clamped B-spline (raw)", bspline_report),
            (f"Safe B-spline (subdiv={subdivs})", safe_report),
        ],
        safety_margin,
    )

    # 附加 RRT*（安全裕度 0.35 m）平滑净空对照，验证采样路径平滑效果。
    rrt_res = rrt_star_search(grid, START, GOAL, clearance_margin=0.35, seed=42)
    if rrt_res.path is not None:
        rrt_raw_rep = check_curve_clearance(rrt_res.path, grid, safety_margin=safety_margin)
        rrt_cubic = natural_cubic_spline(rrt_res.path, samples_per_segment=20)
        rrt_cubic_rep = check_curve_clearance(rrt_cubic, grid, safety_margin=safety_margin)
        rrt_safe, rrt_safe_rep, rrt_sub = safe_clamped_bspline(
            rrt_res.path, grid, safety_margin=safety_margin, max_subdivisions=4, num_samples=260
        )
        _print_clearance_table(
            "RRT* (margin=0.35m, seed=42) Smoothing",
            [
                ("Raw RRT* polyline", rrt_raw_rep),
                ("Natural cubic spline", rrt_cubic_rep),
                (f"Safe B-spline (subdiv={rrt_sub})", rrt_safe_rep),
            ],
            safety_margin,
        )

    rows, cols = len(grid), len(grid[0])
    obstacles = [[int(cell == "#") for cell in row] for row in grid]

    fig, (ax_map, ax_clr) = plt.subplots(
        1, 2, figsize=(13.6, 6.8), gridspec_kw={"width_ratios": [1.12, 1.0]}, layout="constrained"
    )

    # 左图：地图 + 原始折线 + 各平滑曲线 + 碰撞点标注
    ax_map.imshow(obstacles, cmap=ListedColormap(["#f8fafc", "#1e293b"]), vmin=0, vmax=1)
    ax_map.set(
        xlim=(-0.5, cols - 0.5),
        ylim=(rows - 0.5, -0.5),
        xticks=range(0, cols, 2),
        yticks=range(0, rows, 2),
        xlabel="X / Column (m)",
        ylabel="Y / Row (m)",
        title="Original Path vs Spline Smoothing (20x20, 1.0 m/cell)",
    )
    ax_map.xaxis.set_minor_locator(MultipleLocator(1, offset=0.5))
    ax_map.yaxis.set_minor_locator(MultipleLocator(1, offset=0.5))
    ax_map.grid(which="minor", color="#e2e8f0", linewidth=0.6)
    ax_map.tick_params(which="minor", bottom=False, left=False)

    ax_map.plot(
        [p[1] for p in raw_waypoints],
        [p[0] for p in raw_waypoints],
        "--o",
        color="#64748b",
        linewidth=1.5,
        markersize=4,
        label=f"Raw A* ({raw_report.curve_length_m:.1f} m)",
    )
    ax_map.plot(
        [p[1] for p in cubic_curve],
        [p[0] for p in cubic_curve],
        color="#ef4444",
        linewidth=2.0,
        alpha=0.85,
        label=f"Natural cubic ({cubic_report.curve_length_m:.1f} m, min={cubic_report.min_clearance_m:.2f} m)",
    )
    ax_map.plot(
        [p[1] for p in bspline_curve],
        [p[0] for p in bspline_curve],
        color="#3b82f6",
        linewidth=2.0,
        alpha=0.85,
        linestyle="-.",
        label=f"Clamped B-spline ({bspline_report.curve_length_m:.1f} m, min={bspline_report.min_clearance_m:.2f} m)",
    )
    ax_map.plot(
        [p[1] for p in safe_curve],
        [p[0] for p in safe_curve],
        color="#10b981",
        linewidth=2.8,
        label=f"Safe B-spline subdiv={subdivs} ({safe_report.curve_length_m:.1f} m, min={safe_report.min_clearance_m:.2f} m)",
    )

    if cubic_report.collision_indices:
        col_pts = [cubic_curve[i] for i in cubic_report.collision_indices]
        ax_map.scatter(
            [p[1] for p in col_pts],
            [p[0] for p in col_pts],
            marker="x",
            s=28,
            color="#991b1b",
            zorder=6,
            label="Spline collision",
        )

    if safe_report.worst_point is not None and safe_report.min_clearance_m > 0.0:
        wp = safe_report.worst_point
        ax_map.add_patch(
            Circle(
                (wp[1], wp[0]),
                radius=safe_report.min_clearance_m / RESOLUTION,
                fill=False,
                edgecolor="#059669",
                linestyle=":",
                linewidth=1.6,
                zorder=5,
            )
        )

    ax_map.plot(START[1], START[0], "o", color="#16a34a", markersize=9, zorder=7)
    ax_map.plot(GOAL[1], GOAL[0], "D", color="#7e22ce", markersize=9, zorder=7)
    ax_map.legend(
        loc="upper center",
        bbox_to_anchor=(0.5, -0.11),
        ncols=2,
        fontsize=8.2,
        frameon=False,
    )

    # 右图：沿弧长的连续净空剖面
    all_clearances = (
        *cubic_report.clearances,
        *bspline_report.clearances,
        *safe_report.clearances,
    )
    y_min = min(-0.6, min(all_clearances) - 0.2)
    y_max = max(2.2, max(all_clearances) + 0.35, safety_margin + 0.5)

    ax_clr.plot(
        cubic_report.arc_lengths,
        cubic_report.clearances,
        color="#ef4444",
        linewidth=1.8,
        label="Natural cubic spline",
    )
    ax_clr.plot(
        bspline_report.arc_lengths,
        bspline_report.clearances,
        color="#3b82f6",
        linewidth=1.8,
        linestyle="-.",
        label="Clamped B-spline (raw)",
    )
    ax_clr.plot(
        safe_report.arc_lengths,
        safe_report.clearances,
        color="#10b981",
        linewidth=2.4,
        label=f"Safe B-spline (subdiv={subdivs})",
    )
    ax_clr.axhline(0.0, color="#991b1b", linestyle="-", linewidth=1.2, label="Collision boundary (0.0 m)")
    ax_clr.axhline(
        safety_margin,
        color="#d97706",
        linestyle="--",
        linewidth=1.4,
        label=f"Safety margin ({safety_margin:.2f} m)",
    )
    ax_clr.fill_between(
        [0.0, max(cubic_report.curve_length_m, safe_report.curve_length_m, bspline_report.curve_length_m)],
        y_min,
        0.0,
        color="#fee2e2",
        alpha=0.55,
    )
    ax_clr.set(
        xlabel="Arc length along curve (m)",
        ylabel="Nearest obstacle clearance (m)",
        title="Continuous Curve Clearance Profile",
        ylim=(y_min, y_max),
    )
    ax_clr.grid(True, color="#e2e8f0", linewidth=0.8)
    ax_clr.legend(
        loc="upper center",
        bbox_to_anchor=(0.5, -0.11),
        ncols=2,
        fontsize=8.2,
        frameon=False,
    )

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=160)
        plt.close(fig)
        print(f"\nSaved smoothing clearance figure to {output}")
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--margin", type=float, default=0.25, help="Required minimum clearance in meters."
    )
    parser.add_argument(
        "--save", type=Path, metavar="OUTPUT.png", help="Export comparison figure as PNG."
    )
    args = parser.parse_args()
    show_smoothing(args.save, safety_margin=args.margin)


if __name__ == "__main__":
    main()
