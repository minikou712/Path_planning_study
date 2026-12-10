"""固定地图与固定随机种子下对比 A*、Theta* 与 RRT* 的成功率、路径长度与耗时。

实验严格统一以下口径：
- 地图：``week02.benchmark_map.BENCHMARK_GRID``（20×20 栅格，分辨率 1.0 m/格，
  物理尺寸 20 m × 20 m），起点 ``(1, 1)``，终点 ``(18, 18)``。
- 障碍几何：障碍格 ``(r, c)`` 占据闭正方形 ``[r-0.5, r+0.5] × [c-0.5, c+0.5]``，
  三算法均禁止触碰或穿越障碍边界/格角。
- 随机种子：默认 10 组固定种子 ``0..9``；确定性算法 A* 与 Theta* 同样重复运行
  10 次以平滑单次计时抖动。
- 计时口径：使用 ``time.perf_counter()`` 仅包覆单次 ``search(...)`` 调用，不含地图
  构造、动画记录（RRT* 关闭 ``record_history``）、统计汇总和绘图开销。

在项目根目录运行：
    python -B -m week02.benchmark.compare_planners
    python -B -m week02.benchmark.compare_planners --save week02/outputs/benchmark_comparison.png
"""

import argparse
from dataclasses import dataclass
from pathlib import Path
import platform
import statistics
import time

from week01.astar.animate_astar import search as astar_search
from week01.theta_star.animate_theta_star import search as theta_star_search
from week02.benchmark_map import BENCHMARK_GRID, GOAL, RESOLUTION, START, path_length
from week02.rrt_star.animate_rrt_star import search as rrt_star_search


Point = tuple[float, float]
DEFAULT_SEEDS: tuple[int, ...] = tuple(range(10))


@dataclass(frozen=True)
class PlannerSummary:
    """单个规划器在多轮对照实验中的汇总指标。"""

    name: str
    runs: int
    successes: int
    success_rate: float
    mean_length_m: float | None
    std_length_m: float | None
    min_length_m: float | None
    max_length_m: float | None
    mean_time_ms: float
    median_time_ms: float
    min_time_ms: float
    max_time_ms: float
    sample_paths: tuple[tuple[Point, ...], ...]
    best_path: tuple[Point, ...] | None


@dataclass(frozen=True)
class BenchmarkReport:
    """完整的三算法基准对比报告与元数据。"""

    map_rows: int
    map_cols: int
    resolution_m: float
    start: tuple[int, int]
    goal: tuple[int, int]
    seeds: tuple[int, ...]
    rrt_max_iter: int
    rrt_step_size: float
    rrt_rewire_radius: float
    python_version: str
    timing_note: str
    summaries: tuple[PlannerSummary, ...]


def _summarize(
    name: str,
    paths: list[list[Point] | None],
    times_ms: list[float],
    resolution: float,
) -> PlannerSummary:
    runs = len(paths)
    valid_paths = [
        tuple((float(p[0]), float(p[1])) for p in path)
        for path in paths
        if path is not None
    ]
    successes = len(valid_paths)
    lengths = [path_length(p, resolution=resolution) for p in valid_paths]

    if lengths:
        best_idx = min(range(len(lengths)), key=lambda i: lengths[i])
        best_path = valid_paths[best_idx]
        mean_len = statistics.mean(lengths)
        std_len = statistics.pstdev(lengths)
        min_len = min(lengths)
        max_len = max(lengths)
    else:
        best_path = None
        mean_len = std_len = min_len = max_len = None

    return PlannerSummary(
        name=name,
        runs=runs,
        successes=successes,
        success_rate=successes / runs if runs else 0.0,
        mean_length_m=mean_len,
        std_length_m=std_len,
        min_length_m=min_len,
        max_length_m=max_len,
        mean_time_ms=statistics.mean(times_ms),
        median_time_ms=statistics.median(times_ms),
        min_time_ms=min(times_ms),
        max_time_ms=max(times_ms),
        sample_paths=tuple(valid_paths),
        best_path=best_path,
    )


def run_benchmark(
    grid: tuple[str, ...] = BENCHMARK_GRID,
    start: tuple[int, int] = START,
    goal: tuple[int, int] = GOAL,
    *,
    seeds: tuple[int, ...] = DEFAULT_SEEDS,
    rrt_max_iter: int = 1500,
    rrt_step_size: float = 1.8,
    rrt_rewire_radius: float = 3.5,
) -> BenchmarkReport:
    """在固定地图与固定随机种子组上运行 A*、Theta* 与 RRT* 对照实验。"""
    seed_tuple = tuple(seeds)
    repeats = len(seed_tuple)

    astar_paths: list[list[Point] | None] = []
    astar_times: list[float] = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        path, _ = astar_search(grid, start, goal)
        astar_times.append((time.perf_counter() - t0) * 1000.0)
        astar_paths.append(path)

    theta_paths: list[list[Point] | None] = []
    theta_times: list[float] = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        path, _ = theta_star_search(grid, start, goal)
        theta_times.append((time.perf_counter() - t0) * 1000.0)
        theta_paths.append(path)

    rrt_paths: list[list[Point] | None] = []
    rrt_times: list[float] = []
    for seed in seed_tuple:
        t0 = time.perf_counter()
        result = rrt_star_search(
            grid,
            start,
            goal,
            max_iter=rrt_max_iter,
            step_size=rrt_step_size,
            rewire_radius=rrt_rewire_radius,
            clearance_margin=0.0,
            seed=seed,
            record_history=False,
        )
        rrt_times.append((time.perf_counter() - t0) * 1000.0)
        rrt_paths.append(result.path)

    summaries = (
        _summarize("A*", astar_paths, astar_times, RESOLUTION),
        _summarize("Theta*", theta_paths, theta_times, RESOLUTION),
        _summarize("RRT*", rrt_paths, rrt_times, RESOLUTION),
    )

    return BenchmarkReport(
        map_rows=len(grid),
        map_cols=len(grid[0]),
        resolution_m=RESOLUTION,
        start=start,
        goal=goal,
        seeds=seed_tuple,
        rrt_max_iter=rrt_max_iter,
        rrt_step_size=rrt_step_size,
        rrt_rewire_radius=rrt_rewire_radius,
        python_version=platform.python_version(),
        timing_note="time.perf_counter() pure search() call only; excludes map setup, history logging, and plotting",
        summaries=summaries,
    )


def format_report(report: BenchmarkReport) -> str:
    """将基准报告格式化为包含所有验收元数据的可读文本表格。"""
    lines = [
        "=== Week 2 Planner Benchmark: A* vs Theta* vs RRT* ===",
        f"Map dimensions : {report.map_rows}x{report.map_cols} cells "
        f"({report.map_rows * report.resolution_m:.1f} m x {report.map_cols * report.resolution_m:.1f} m)",
        f"Resolution     : {report.resolution_m:.1f} m/cell",
        f"Start -> Goal  : {report.start} -> {report.goal}",
        f"Random seeds   : {report.seeds} (n={len(report.seeds)})",
        f"RRT* params    : max_iter={report.rrt_max_iter}, step_size={report.rrt_step_size}, "
        f"rewire_radius={report.rrt_rewire_radius}",
        f"Python         : {report.python_version}",
        f"Timing scope   : {report.timing_note}",
        "",
        f"{'Planner':<10} {'Success':>10} {'Len mean±std (m)':>20} {'Len min..max (m)':>20} "
        f"{'Time med (ms)':>14} {'Time mean (ms)':>15}",
        "-" * 94,
    ]
    for s in report.summaries:
        success_str = f"{s.successes}/{s.runs} ({s.success_rate * 100:.0f}%)"
        if s.mean_length_m is not None and s.std_length_m is not None:
            len_ms = f"{s.mean_length_m:.2f} ± {s.std_length_m:.2f}"
            len_rng = f"{s.min_length_m:.2f} .. {s.max_length_m:.2f}"
        else:
            len_ms = "N/A"
            len_rng = "N/A"
        lines.append(
            f"{s.name:<10} {success_str:>10} {len_ms:>20} {len_rng:>20} "
            f"{s.median_time_ms:>14.2f} {s.mean_time_ms:>15.2f}"
        )
    return "\n".join(lines)


def plot_benchmark(
    report: BenchmarkReport,
    grid: tuple[str, ...] = BENCHMARK_GRID,
    output: Path | None = None,
) -> None:
    """绘制三算法路径并排对比图与长度/耗时汇总柱状图。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.ticker import MultipleLocator

    rows, cols = len(grid), len(grid[0])
    obstacles = [[int(cell == "#") for cell in row] for row in grid]
    by_name = {s.name: s for s in report.summaries}

    fig, axes = plt.subplots(2, 2, figsize=(12.4, 10.6), layout="constrained")
    planner_specs = [
        ("A*", axes[0, 0], "#2563eb"),
        ("Theta*", axes[0, 1], "#059669"),
        ("RRT*", axes[1, 0], "#ea580c"),
    ]

    for name, ax, color in planner_specs:
        summary = by_name[name]
        ax.imshow(obstacles, cmap=ListedColormap(["#f8fafc", "#1e293b"]), vmin=0, vmax=1)
        ax.set(
            xlim=(-0.5, cols - 0.5),
            ylim=(rows - 0.5, -0.5),
            xticks=range(0, cols, 4),
            yticks=range(0, rows, 4),
            xlabel="X / Column (m)",
            ylabel="Y / Row (m)",
        )
        ax.xaxis.set_minor_locator(MultipleLocator(1, offset=0.5))
        ax.yaxis.set_minor_locator(MultipleLocator(1, offset=0.5))
        ax.grid(which="minor", color="#e2e8f0", linewidth=0.5)
        ax.tick_params(which="minor", bottom=False, left=False)

        if name == "RRT*":
            for path in summary.sample_paths:
                ax.plot(
                    [p[1] for p in path],
                    [p[0] for p in path],
                    color="#fb923c",
                    linewidth=1.1,
                    alpha=0.35,
                    zorder=3,
                )

        if summary.best_path is not None:
            ax.plot(
                [p[1] for p in summary.best_path],
                [p[0] for p in summary.best_path],
                color=color,
                linewidth=2.8,
                zorder=4,
                label="Best path" if name == "RRT*" else f"{name} path",
            )

        ax.plot(report.start[1], report.start[0], "o", color="#16a34a", markersize=8, zorder=5)
        ax.plot(report.goal[1], report.goal[0], "D", color="#7e22ce", markersize=8, zorder=5)
        len_text = (
            f"{summary.mean_length_m:.2f}±{summary.std_length_m:.2f} m"
            if summary.mean_length_m is not None
            else "no path"
        )
        ax.set_title(
            f"{name} | success={summary.successes}/{summary.runs} | len={len_text} | "
            f"med={summary.median_time_ms:.2f} ms",
            fontsize=10,
            loc="left",
        )

    # 右下子图：路径长度均值与中位耗时（对数刻度）并排对比
    ax_bar = axes[1, 1]
    names = [s.name for s in report.summaries]
    x_pos = list(range(len(names)))
    lengths = [s.mean_length_m or 0.0 for s in report.summaries]
    len_stds = [s.std_length_m or 0.0 for s in report.summaries]
    times_med = [s.median_time_ms for s in report.summaries]

    width = 0.36
    bars_len = ax_bar.bar(
        [x - width / 2 for x in x_pos],
        lengths,
        width=width,
        yerr=len_stds,
        capsize=4,
        color=["#2563eb", "#059669", "#ea580c"],
        alpha=0.88,
        label="Mean path length (m)",
    )
    ax_bar.set_ylabel("Path length (m)", color="#1e293b")
    ax_bar.set_xticks(x_pos, names)
    max_len = max(lengths) if lengths else 0.0
    ax_bar.set_ylim(0, max_len * 1.28 if max_len > 0.0 else 1.0)
    ax_bar.grid(axis="y", color="#e2e8f0", linewidth=0.7)

    for bar, val in zip(bars_len, lengths):
        ax_bar.text(
            bar.get_x() + bar.get_width() / 2,
            val + 1.2,
            f"{val:.1f} m",
            ha="center",
            va="bottom",
            fontsize=9,
            fontweight="bold",
        )

    ax_time = ax_bar.twinx()
    bars_time = ax_time.bar(
        [x + width / 2 for x in x_pos],
        times_med,
        width=width,
        color="#64748b",
        alpha=0.65,
        hatch="//",
        edgecolor="#334155",
        label="Median runtime (ms, log)",
    )
    ax_time.set_yscale("log")
    ax_time.set_ylabel("Median runtime (ms, log scale)", color="#334155")
    positive_times = [t for t in times_med if t > 0.0]
    low_time = min(0.1, min(positive_times) * 0.5) if positive_times else 0.1
    high_time = max(positive_times) * 5.0 if positive_times else 10.0
    ax_time.set_ylim(low_time, high_time)

    for bar, val in zip(bars_time, times_med):
        ax_time.text(
            bar.get_x() + bar.get_width() / 2,
            val * 1.22,
            f"{val:.2f} ms",
            ha="center",
            va="bottom",
            fontsize=8.5,
            color="#334155",
        )

    ax_bar.set_title(
        f"Summary ({report.map_rows}x{report.map_cols}, {report.resolution_m:.1f} m/cell, "
        f"seeds={report.seeds[0]}..{report.seeds[-1]})",
        fontsize=10,
        loc="left",
    )
    h1, l1 = ax_bar.get_legend_handles_labels()
    h2, l2 = ax_time.get_legend_handles_labels()
    ax_bar.legend(
        h1 + h2,
        l1 + l2,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.10),
        ncols=2,
        fontsize=8.5,
        frameon=False,
    )

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=160)
        plt.close(fig)
        print(f"\nSaved benchmark comparison figure to {output}")
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--rrt-iter", type=int, default=1500, help="RRT* iterations per random seed."
    )
    parser.add_argument(
        "--save", type=Path, metavar="OUTPUT.png", help="Export comparison figure as PNG."
    )
    args = parser.parse_args()
    report = run_benchmark(rrt_max_iter=args.rrt_iter)
    print(format_report(report))
    if args.save:
        plot_benchmark(report, output=args.save)


if __name__ == "__main__":
    main()
