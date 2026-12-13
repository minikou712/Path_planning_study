"""统一三维体素场景下对比 3D A*、3D Theta* 与 3D RRT*，并导出 3D 静态图与交互网页。

实验口径：
- 三维场景：``week02.benchmark3d.scene3d.SCENE_3D``（14×10×7 体素，分辨率 1.0 m/体素，
  物理尺寸 14 m × 10 m × 7 m），起点 ``(1, 2, 1)``，终点 ``(12, 7, 1)``。
- 直接复用第 1 周的 ``week01.astar3d.animate_astar3d.search`` 与
  ``week01.theta_star3d.animate_theta_star3d.search``，以及本期 3D RRT*。
- 随机种子：默认 10 组固定种子 ``0..9``；确定性算法同样重复 10 次平滑计时抖动。
- 计时口径：``time.perf_counter()`` 仅包覆单次纯 ``search(...)`` 调用。

在项目根目录运行：
    python -B -m week02.benchmark3d.compare_3d
    python -B -m week02.benchmark3d.compare_3d \
        --save week02/outputs/benchmark_3d_comparison.png \
        --html week02/outputs/benchmark_3d_interactive.html
"""

import argparse
from dataclasses import dataclass
from pathlib import Path
import platform
import statistics
import time

from week01.astar3d.animate_astar3d import search as astar3d_search
from week01.theta_star3d.animate_theta_star3d import search as theta_star3d_search
from week02.benchmark3d.rrt_star3d import search as rrt_star3d_search
from week02.benchmark3d.scene3d import (
    GOAL_3D,
    Grid3D,
    Point3D,
    RESOLUTION,
    SCENE_3D,
    START_3D,
    extract_voxels,
    path_length_3d,
    scene_shape,
    total_climb_3d,
)


DEFAULT_SEEDS: tuple[int, ...] = tuple(range(10))


@dataclass(frozen=True)
class PlannerSummary3D:
    """单个三维规划器在多轮对照实验中的汇总指标。"""

    name: str
    runs: int
    successes: int
    success_rate: float
    mean_length_m: float | None
    std_length_m: float | None
    min_length_m: float | None
    max_length_m: float | None
    mean_climb_m: float | None
    mean_time_ms: float
    median_time_ms: float
    sample_paths: tuple[tuple[Point3D, ...], ...]
    best_path: tuple[Point3D, ...] | None


@dataclass(frozen=True)
class BenchmarkReport3D:
    """三维三算法对照报告与元数据。"""

    size_x: int
    size_y: int
    size_z: int
    resolution_m: float
    start: tuple[int, int, int]
    goal: tuple[int, int, int]
    seeds: tuple[int, ...]
    rrt_max_iter: int
    rrt_step_size: float
    rrt_rewire_radius: float
    python_version: str
    timing_note: str
    summaries: tuple[PlannerSummary3D, ...]


def _summarize_3d(
    name: str,
    paths: list[list[Point3D] | None],
    times_ms: list[float],
    resolution: float,
) -> PlannerSummary3D:
    runs = len(paths)
    valid = [
        tuple((float(p[0]), float(p[1]), float(p[2])) for p in path)
        for path in paths
        if path is not None
    ]
    successes = len(valid)
    lengths = [path_length_3d(p, resolution=resolution) for p in valid]
    climbs = [total_climb_3d(p, resolution=resolution) for p in valid]

    if lengths:
        best_idx = min(range(len(lengths)), key=lambda i: lengths[i])
        best_path = valid[best_idx]
        mean_len = statistics.mean(lengths)
        std_len = statistics.pstdev(lengths)
        min_len = min(lengths)
        max_len = max(lengths)
        mean_climb = statistics.mean(climbs)
    else:
        best_path = None
        mean_len = std_len = min_len = max_len = mean_climb = None

    return PlannerSummary3D(
        name=name,
        runs=runs,
        successes=successes,
        success_rate=successes / runs if runs else 0.0,
        mean_length_m=mean_len,
        std_length_m=std_len,
        min_length_m=min_len,
        max_length_m=max_len,
        mean_climb_m=mean_climb,
        mean_time_ms=statistics.mean(times_ms),
        median_time_ms=statistics.median(times_ms),
        sample_paths=tuple(valid),
        best_path=best_path,
    )


def run_benchmark_3d(
    grid: Grid3D = SCENE_3D,
    start: tuple[int, int, int] = START_3D,
    goal: tuple[int, int, int] = GOAL_3D,
    *,
    seeds: tuple[int, ...] = DEFAULT_SEEDS,
    rrt_max_iter: int = 1600,
    rrt_step_size: float = 1.6,
    rrt_rewire_radius: float = 3.2,
) -> BenchmarkReport3D:
    """在统一三维体素场景上运行 3D A*、3D Theta* 与 3D RRT* 对照实验。"""
    seed_tuple = tuple(seeds)
    if not seed_tuple:
        raise ValueError("seeds must not be empty")
    repeats = len(seed_tuple)

    astar_paths: list[list[Point3D] | None] = []
    astar_times: list[float] = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        path, _ = astar3d_search(grid, start, goal)
        astar_times.append((time.perf_counter() - t0) * 1000.0)
        astar_paths.append(path)

    theta_paths: list[list[Point3D] | None] = []
    theta_times: list[float] = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        path, _ = theta_star3d_search(grid, start, goal)
        theta_times.append((time.perf_counter() - t0) * 1000.0)
        theta_paths.append(path)

    rrt_paths: list[list[Point3D] | None] = []
    rrt_times: list[float] = []
    for seed in seed_tuple:
        t0 = time.perf_counter()
        res = rrt_star3d_search(
            grid,
            start,
            goal,
            max_iter=rrt_max_iter,
            step_size=rrt_step_size,
            rewire_radius=rrt_rewire_radius,
            seed=seed,
            record_history=False,
        )
        rrt_times.append((time.perf_counter() - t0) * 1000.0)
        rrt_paths.append(res.path)

    size_x, size_y, size_z = scene_shape(grid)
    summaries = (
        _summarize_3d("3D A*", astar_paths, astar_times, RESOLUTION),
        _summarize_3d("3D Theta*", theta_paths, theta_times, RESOLUTION),
        _summarize_3d("3D RRT*", rrt_paths, rrt_times, RESOLUTION),
    )

    return BenchmarkReport3D(
        size_x=size_x,
        size_y=size_y,
        size_z=size_z,
        resolution_m=RESOLUTION,
        start=start,
        goal=goal,
        seeds=seed_tuple,
        rrt_max_iter=rrt_max_iter,
        rrt_step_size=rrt_step_size,
        rrt_rewire_radius=rrt_rewire_radius,
        python_version=platform.python_version(),
        timing_note="time.perf_counter() pure search() call only; excludes scene setup, logging, and plotting",
        summaries=summaries,
    )


def format_report_3d(report: BenchmarkReport3D) -> str:
    """将三维基准对比结果格式化为可读文本表格。"""
    lines = [
        "=== Week 2 Extension: 3D Planner Benchmark (3D A* vs 3D Theta* vs 3D RRT*) ===",
        f"Scene shape    : {report.size_x}x{report.size_y}x{report.size_z} voxels "
        f"({report.size_x * report.resolution_m:.1f} m x {report.size_y * report.resolution_m:.1f} m x "
        f"{report.size_z * report.resolution_m:.1f} m)",
        f"Resolution     : {report.resolution_m:.1f} m/voxel",
        f"Start -> Goal  : {report.start} -> {report.goal}",
        f"Random seeds   : {report.seeds} (n={len(report.seeds)})",
        f"3D RRT* params : max_iter={report.rrt_max_iter}, step_size={report.rrt_step_size}, "
        f"rewire_radius={report.rrt_rewire_radius}",
        f"Python         : {report.python_version}",
        f"Timing scope   : {report.timing_note}",
        "",
        f"{'Planner':<11} {'Success':>10} {'3D Len mean±std(m)':>20} {'Min..Max (m)':>16} "
        f"{'Climb(m)':>9} {'Med(ms)':>10}",
        "-" * 82,
    ]
    for s in report.summaries:
        suc = f"{s.successes}/{s.runs} ({s.success_rate * 100:.0f}%)"
        if s.mean_length_m is not None and s.std_length_m is not None and s.mean_climb_m is not None:
            l_str = f"{s.mean_length_m:.2f} ± {s.std_length_m:.2f}"
            rng_str = f"{s.min_length_m:.2f}..{s.max_length_m:.2f}"
            cl_str = f"{s.mean_climb_m:.2f}"
        else:
            l_str = rng_str = cl_str = "N/A"
        lines.append(
            f"{s.name:<11} {suc:>10} {l_str:>20} {rng_str:>16} {cl_str:>9} {s.median_time_ms:>10.2f}"
        )
    return "\n".join(lines)


def plot_benchmark_3d(
    report: BenchmarkReport3D,
    grid: Grid3D = SCENE_3D,
    output: Path | None = None,
) -> None:
    """绘制四宫格 3D 静态对比图（三算法独立立体场景 + 地面投影 + 指标汇总柱状图）。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    import numpy as np
    from matplotlib import pyplot as plt

    occupied = np.array([[list(row) for row in layer] for layer in grid]).transpose(2, 1, 0) == "#"
    size_x, size_y, size_z = occupied.shape
    corners = np.indices(tuple(s + 1 for s in occupied.shape)) - 0.5

    z_idx = np.broadcast_to(np.arange(size_z), occupied.shape)
    facecolors = np.empty(occupied.shape, dtype=object)
    layer_palette = ["#94a3b8", "#7a8fa6", "#64748b", "#4f647a", "#475569", "#334155", "#1e293b"]
    for z in range(size_z):
        facecolors[z_idx == z] = layer_palette[z % len(layer_palette)]

    by_name = {s.name: s for s in report.summaries}
    fig = plt.figure(figsize=(13.4, 10.6), layout="constrained")
    specs = [
        ("3D A*", 1, "#2563eb"),
        ("3D Theta*", 2, "#059669"),
        ("3D RRT*", 3, "#ea580c"),
    ]

    for name, slot, color in specs:
        ax = fig.add_subplot(2, 2, slot, projection="3d")
        summary = by_name[name]
        ax.voxels(
            *corners,
            occupied,
            facecolors=facecolors,
            edgecolors="#334155",
            linewidth=0.28,
            alpha=0.38,
        )
        ax.set(
            xlabel="X (m)",
            ylabel="Y (m)",
            zlabel="Z (m)",
            xlim=(-0.5, size_x - 0.5),
            ylim=(-0.5, size_y - 0.5),
            zlim=(-0.5, size_z - 0.5),
        )
        ax.set_box_aspect((size_x, size_y, size_z * 1.15))
        ax.view_init(elev=27, azim=-56)

        if name == "3D RRT*":
            for path in summary.sample_paths:
                xs, ys, zs = zip(*path)
                ax.plot(xs, ys, zs, color="#fb923c", linewidth=1.0, alpha=0.32, zorder=4)

        if summary.best_path is not None:
            xs, ys, zs = zip(*summary.best_path)
            # 地面投影线（z=-0.48），直观衬托三维爬升高度
            ax.plot(xs, ys, [-0.48] * len(xs), color=color, linestyle="--", linewidth=1.1, alpha=0.45)
            ax.plot(xs, ys, zs, color=color, linewidth=3.0, zorder=6)
            ax.scatter(xs, ys, zs, color=color, s=14, alpha=0.85, zorder=6)

        ax.plot([report.start[0]], [report.start[1]], [report.start[2]], "o", color="#16a34a", markersize=8, zorder=7)
        ax.plot([report.goal[0]], [report.goal[1]], [report.goal[2]], "D", color="#7e22ce", markersize=8, zorder=7)

        len_txt = f"{summary.mean_length_m:.2f}±{summary.std_length_m:.2f}m" if summary.mean_length_m else "N/A"
        cl_txt = f"{summary.mean_climb_m:.1f}m" if summary.mean_climb_m is not None else "N/A"
        ax.set_title(
            f"{name} | ok={summary.successes}/{summary.runs} | len={len_txt} | climb={cl_txt} | {summary.median_time_ms:.1f}ms",
            fontsize=9.6,
            loc="left",
        )

    # 右下子图：三维航程、正向爬升与中位耗时（对数轴）汇总对比
    ax_bar = fig.add_subplot(2, 2, 4)
    names = [s.name for s in report.summaries]
    x_pos = list(range(len(names)))
    lengths = [s.mean_length_m or 0.0 for s in report.summaries]
    len_stds = [s.std_length_m or 0.0 for s in report.summaries]
    climbs = [s.mean_climb_m or 0.0 for s in report.summaries]
    times_med = [s.median_time_ms for s in report.summaries]

    w = 0.25
    b_len = ax_bar.bar(
        [x - w for x in x_pos],
        lengths,
        width=w,
        yerr=len_stds,
        capsize=3,
        color=["#2563eb", "#059669", "#ea580c"],
        alpha=0.9,
        label="Mean 3D length (m)",
    )
    b_climb = ax_bar.bar(
        x_pos,
        climbs,
        width=w,
        color="#14b8a6",
        alpha=0.85,
        label="Mean total climb (m)",
    )
    max_y = max(lengths + climbs) if (lengths or climbs) else 0.0
    ax_bar.set_ylim(0, max_y * 1.28 if max_y > 0 else 1.0)
    ax_bar.set_ylabel("Distance / Climb (m)")
    ax_bar.set_xticks(x_pos, names)
    ax_bar.grid(axis="y", color="#e2e8f0", linewidth=0.7)

    for bar, val in zip(b_len, lengths):
        ax_bar.text(bar.get_x() + bar.get_width() / 2, val + 0.5, f"{val:.1f}m", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    for bar, val in zip(b_climb, climbs):
        ax_bar.text(bar.get_x() + bar.get_width() / 2, val + 0.5, f"{val:.1f}m", ha="center", va="bottom", fontsize=8.2, color="#0f766e")

    ax_time = ax_bar.twinx()
    b_time = ax_time.bar(
        [x + w for x in x_pos],
        times_med,
        width=w,
        color="#64748b",
        alpha=0.65,
        hatch="//",
        edgecolor="#334155",
        label="Median runtime (ms, log)",
    )
    ax_time.set_yscale("log")
    pos_t = [t for t in times_med if t > 0]
    ax_time.set_ylim(min(0.1, min(pos_t) * 0.5) if pos_t else 0.1, max(pos_t) * 5.0 if pos_t else 10.0)
    ax_time.set_ylabel("Median runtime (ms, log scale)", color="#334155")
    for bar, val in zip(b_time, times_med):
        ax_time.text(bar.get_x() + bar.get_width() / 2, val * 1.22, f"{val:.1f}ms", ha="center", va="bottom", fontsize=8.2, color="#334155")

    ax_bar.set_title(
        f"3D Summary ({report.size_x}x{report.size_y}x{report.size_z}, {report.resolution_m:.1f}m/voxel, seeds={report.seeds[0]}..{report.seeds[-1]})",
        fontsize=9.8,
        loc="left",
    )
    h1, l1 = ax_bar.get_legend_handles_labels()
    h2, l2 = ax_time.get_legend_handles_labels()
    ax_bar.legend(
        h1 + h2,
        l1 + l2,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.11),
        ncols=2,
        frameon=False,
        fontsize=8.5,
    )

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=165)
        plt.close(fig)
        print(f"\nSaved 3D benchmark comparison figure to {output}")
    else:
        plt.show()


def export_plotly_3d(
    report: BenchmarkReport3D,
    grid: Grid3D = SCENE_3D,
    output: Path = Path("week02/outputs/benchmark_3d_interactive.html"),
) -> None:
    """用 Plotly 导出可 360° 鼠标拖拽旋转、独立开关各算法航线的离线 3D 交互 HTML。"""
    import plotly.graph_objects as go

    # 将所有障碍体素合并为单个高性能 Mesh3d（每个立方体 8 顶点、12 三角面）
    vx: list[float] = []
    vy: list[float] = []
    vz: list[float] = []
    ti: list[int] = []
    tj: list[int] = []
    tk: list[int] = []
    intensity: list[float] = []

    cube_offsets = (
        (-0.5, -0.5, -0.5), (0.5, -0.5, -0.5), (0.5, 0.5, -0.5), (-0.5, 0.5, -0.5),
        (-0.5, -0.5, 0.5),  (0.5, -0.5, 0.5),  (0.5, 0.5, 0.5),  (-0.5, 0.5, 0.5),
    )
    cube_faces = (
        (0, 1, 2), (0, 2, 3),  # bottom
        (4, 6, 5), (4, 7, 6),  # top
        (0, 4, 5), (0, 5, 1),  # front
        (2, 6, 7), (2, 7, 3),  # back
        (0, 3, 7), (0, 7, 4),  # left
        (1, 5, 6), (1, 6, 2),  # right
    )

    for ox, oy, oz in extract_voxels(grid):
        base = len(vx)
        for dx, dy, dz in cube_offsets:
            vx.append(ox + dx)
            vy.append(oy + dy)
            vz.append(oz + dz)
            intensity.append(oz + dz + 0.5)
        for a, b, c in cube_faces:
            ti.append(base + a)
            tj.append(base + b)
            tk.append(base + c)

    fig = go.Figure()
    fig.add_trace(
        go.Mesh3d(
            x=vx,
            y=vy,
            z=vz,
            i=ti,
            j=tj,
            k=tk,
            intensity=intensity,
            colorscale=[[0.0, "#64748b"], [0.5, "#475569"], [1.0, "#1e293b"]],
            showscale=False,
            opacity=0.58,
            flatshading=True,
            name="3D 障碍体素",
            hoverinfo="skip",
        )
    )

    by_name = {s.name: s for s in report.summaries}
    styles = [
        ("3D A*", "#2563eb", "solid", 6),
        ("3D Theta*", "#059669", "solid", 7),
        ("3D RRT*", "#ea580c", "solid", 7),
    ]
    for name, color, dash, width in styles:
        s = by_name[name]
        if s.best_path is None:
            continue
        xs, ys, zs = zip(*s.best_path)
        fig.add_trace(
            go.Scatter3d(
                x=xs,
                y=ys,
                z=zs,
                mode="lines+markers",
                line=dict(color=color, width=width, dash=dash),
                marker=dict(size=3.5, color=color),
                name=(
                    f"{name} (len={s.mean_length_m:.2f}m, "
                    f"climb={s.mean_climb_m:.1f}m, {s.median_time_ms:.1f}ms)"
                ),
            )
        )

    fig.add_trace(
        go.Scatter3d(
            x=[report.start[0]],
            y=[report.start[1]],
            z=[report.start[2]],
            mode="markers+text",
            marker=dict(size=8, color="#16a34a", symbol="circle"),
            text=["Start"],
            textposition="top center",
            name="起点 Start",
        )
    )
    fig.add_trace(
        go.Scatter3d(
            x=[report.goal[0]],
            y=[report.goal[1]],
            z=[report.goal[2]],
            mode="markers+text",
            marker=dict(size=8, color="#7e22ce", symbol="diamond"),
            text=["Goal"],
            textposition="top center",
            name="终点 Goal",
        )
    )

    fig.update_layout(
        title=(
            f"3D 路径规划三算法交互对比（{report.size_x}×{report.size_y}×{report.size_z}，"
            f"{report.resolution_m:.1f} m/体素，可拖拽旋转与缩放）"
        ),
        scene=dict(
            xaxis=dict(title="X (m)", range=[-0.5, report.size_x - 0.5]),
            yaxis=dict(title="Y (m)", range=[-0.5, report.size_y - 0.5]),
            zaxis=dict(title="Z (m)", range=[-0.5, report.size_z - 0.5]),
            aspectmode="data",
            camera=dict(eye=dict(x=1.45, y=-1.65, z=1.15)),
        ),
        legend=dict(orientation="h", yanchor="bottom", y=-0.05, xanchor="center", x=0.5),
        margin=dict(l=0, r=0, b=40, t=48),
    )

    output.parent.mkdir(parents=True, exist_ok=True)
    fig.write_html(str(output), include_plotlyjs=True)
    print(f"Saved interactive 3D Plotly HTML to {output}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rrt-iter", type=int, default=1600, help="3D RRT* iterations per seed.")
    parser.add_argument("--save", type=Path, metavar="OUTPUT.png", help="Export 3D comparison PNG.")
    parser.add_argument("--html", type=Path, metavar="OUTPUT.html", help="Export interactive 3D Plotly HTML.")
    args = parser.parse_args()

    report = run_benchmark_3d(rrt_max_iter=args.rrt_iter)
    print(format_report_3d(report))
    if args.save:
        plot_benchmark_3d(report, output=args.save)
    if args.html:
        export_plotly_3d(report, output=args.html)


if __name__ == "__main__":
    main()
