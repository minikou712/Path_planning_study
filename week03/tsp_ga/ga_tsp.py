"""纯标准库手写遗传算法（GA）与 2-opt 局部搜索求解固定种子 30 点 TSP。

核心算子说明：
- 染色体编码：固定起降点 ``0``，对剩余巡检点 ``1..n-1`` 进行排列编码，解码时在首尾补 ``0`` 闭合。
- 选择（Tournament Selection）：随机抽取 ``k`` 个个体，选适应度最高（路径最短）者进入繁殖。
- 顺序交叉（Order Crossover, OX）：随机截取父代 1 的连续子段保留到子代对应位置，其余基因
  按父代 2 中的出现顺序依次填入空位，严格保持合法排列（无重复、无遗漏）。
- 变异（Inversion + Swap）：优先以段倒置（2-opt 风格微扰）或两点交换打破早熟收敛。
- 精英保留（Elitism）：每代直接保留最优 ``elite_size`` 个个体，保证最优解单调不退化。
- 2-opt 局部搜索：迭代翻转交叉边直至局部最优，用于对照纯 GA 的解质量差距（Gap%）。

在项目根目录运行：
    python -B -m week03.tsp_ga.ga_tsp
    python -B -m week03.tsp_ga.ga_tsp --save week03/outputs/tsp_ga_convergence.png
"""

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
from math import dist
from pathlib import Path
import random
import statistics
import time


Point2D = tuple[float, float]


@dataclass(frozen=True)
class TSPResult:
    """TSP 求解结果与收敛历程。"""

    method: str
    tour: tuple[int, ...]
    length_m: float
    elapsed_ms: float
    best_history: tuple[float, ...]
    mean_history: tuple[float, ...]


def generate_pv_fault_points(
    n: int = 30,
    *,
    seed: int = 42,
    width: float = 300.0,
    height: float = 200.0,
    depot: Point2D = (0.0, 0.0),
) -> tuple[Point2D, ...]:
    """生成固定种子的 n 点光伏巡检坐标（索引 0 为起降点）。"""
    if n < 2:
        raise ValueError(f"n must be >= 2, got {n}")
    rng = random.Random(seed)
    pts: list[Point2D] = [depot]
    for _ in range(n - 1):
        pts.append((round(rng.uniform(15.0, width), 2), round(rng.uniform(10.0, height), 2)))
    return tuple(pts)


def build_euclidean_matrix(points: Sequence[Point2D]) -> tuple[tuple[float, ...], ...]:
    """根据二维坐标列表构造 N×N 对称欧氏距离矩阵。"""
    return tuple(tuple(dist(a, b) for b in points) for a in points)


def tour_length(tour: Sequence[int], dist_matrix: Sequence[Sequence[float]]) -> float:
    """计算闭合回路（如 [0, ..., 0]）总代价。"""
    if len(tour) < 2:
        return 0.0
    return sum(dist_matrix[a][b] for a, b in zip(tour, tour[1:]))


def order_crossover(
    parent1: Sequence[int], parent2: Sequence[int], rng: random.Random
) -> list[int]:
    """顺序交叉（OX）：保留 parent1 的连续片段，其余按 parent2 顺序填充。"""
    size = len(parent1)
    if size <= 2:
        return list(parent1)
    left, right = sorted(rng.sample(range(size), 2))
    child: list[int | None] = [None] * size
    child[left : right + 1] = parent1[left : right + 1]
    used = set(parent1[left : right + 1])

    fill_pos = (right + 1) % size
    for gene in parent2[right + 1 :] + list(parent2[: right + 1]):
        if gene not in used:
            child[fill_pos] = gene
            fill_pos = (fill_pos + 1) % size
    return [g for g in child if g is not None]


def _mutate(chrom: list[int], rng: random.Random) -> list[int]:
    size = len(chrom)
    if size <= 1:
        return chrom
    i, j = sorted(rng.sample(range(size), 2))
    if rng.random() < 0.75:
        # 段倒置（inversion）对平面 TSP 去交叉特别有效
        chrom[i : j + 1] = reversed(chrom[i : j + 1])
    else:
        chrom[i], chrom[j] = chrom[j], chrom[i]
    return chrom


def two_opt_improve(
    tour: Sequence[int], dist_matrix: Sequence[Sequence[float]]
) -> list[int]:
    """经典 2-opt 局部搜索：不断翻转缩短闭合回路总长的子段，兼容对称与不对称矩阵。"""
    route = list(tour)
    n = len(route) - 1  # 不含末尾闭合的起点
    if n < 4:
        return route

    mat_n = len(dist_matrix)
    is_symmetric = all(
        abs(dist_matrix[u][v] - dist_matrix[v][u]) <= 1e-9
        for u in range(mat_n)
        for v in range(u + 1, mat_n)
    )

    improved = True
    while improved:
        improved = False
        for i in range(1, n - 1):
            a, b = route[i - 1], route[i]
            for j in range(i + 1, n):
                c, d = route[j], route[j + 1]
                if is_symmetric:
                    old_cost = dist_matrix[a][b] + dist_matrix[c][d]
                    new_cost = dist_matrix[a][c] + dist_matrix[b][d]
                else:
                    old_cost = tour_length(route[i - 1 : j + 2], dist_matrix)
                    cand_sub = [a, *reversed(route[i : j + 1]), d]
                    new_cost = tour_length(cand_sub, dist_matrix)
                if new_cost + 1e-9 < old_cost:
                    route[i : j + 1] = reversed(route[i : j + 1])
                    improved = True
                    b = route[i]
    return route


def _normalize_matrix(
    points_or_matrix: Sequence[Point2D] | Sequence[Sequence[float]],
) -> tuple[tuple[float, ...], ...]:
    if not points_or_matrix:
        raise ValueError("Input must not be empty")
    n = len(points_or_matrix)
    first = points_or_matrix[0]
    if len(first) == n and n != 2:
        return tuple(tuple(float(v) for v in row) for row in points_or_matrix)
    if len(first) == 2 and n != 2:
        return build_euclidean_matrix(points_or_matrix)  # type: ignore[arg-type]
    if n == 2 and len(first) == 2:
        # 若对角为 0 则视为 2x2 距离矩阵，否则视为 2 个二维坐标点
        if first[0] == 0.0 and points_or_matrix[1][1] == 0.0:
            return tuple(tuple(float(v) for v in row) for row in points_or_matrix)
        return build_euclidean_matrix(points_or_matrix)  # type: ignore[arg-type]
    raise ValueError("Input must be either a sequence of (x, y) points or an N×N distance matrix")


def solve_tsp_nn_2opt(
    points_or_matrix: Sequence[Point2D] | Sequence[Sequence[float]],
    *,
    depot: int = 0,
) -> TSPResult:
    """最近邻构造 + 2-opt 局部搜索基线。"""
    mat = _normalize_matrix(points_or_matrix)
    n = len(mat)
    t0 = time.perf_counter()

    unvisited = set(range(n))
    unvisited.remove(depot)
    route = [depot]
    while unvisited:
        cur = route[-1]
        nxt = min(unvisited, key=lambda j: mat[cur][j])
        route.append(nxt)
        unvisited.remove(nxt)
    route.append(depot)

    improved = two_opt_improve(route, mat)
    length = tour_length(improved, mat)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return TSPResult(
        method="NN + 2-opt",
        tour=tuple(improved),
        length_m=length,
        elapsed_ms=elapsed_ms,
        best_history=(length,),
        mean_history=(length,),
    )


def solve_tsp_ga(
    points_or_matrix: Sequence[Point2D] | Sequence[Sequence[float]],
    *,
    depot: int = 0,
    pop_size: int = 120,
    generations: int = 350,
    crossover_rate: float = 0.90,
    mutation_rate: float = 0.25,
    elite_size: int = 4,
    tournament_k: int = 4,
    seed: int = 42,
    local_search_2opt: bool = False,
) -> TSPResult:
    """手写遗传算法（OX 交叉 + 倒置/交换变异 + 精英保留）求解闭合 TSP。"""
    mat = _normalize_matrix(points_or_matrix)
    n = len(mat)
    if not (0 <= depot < n):
        raise ValueError(f"depot must be in [0, {n - 1}], got {depot}")
    if pop_size < 4 or generations < 1:
        raise ValueError("pop_size must be >= 4 and generations >= 1")

    t0 = time.perf_counter()
    rng = random.Random(seed)
    cities = [i for i in range(n) if i != depot]

    def eval_chrom(chrom: Sequence[int]) -> float:
        total = mat[depot][chrom[0]] + mat[chrom[-1]][depot]
        for a, b in zip(chrom, chrom[1:]):
            total += mat[a][b]
        return total

    population: list[list[int]] = []
    for _ in range(pop_size):
        cand = list(cities)
        rng.shuffle(cand)
        population.append(cand)

    best_history: list[float] = []
    mean_history: list[float] = []

    def tournament_pick(scored: list[tuple[float, list[int]]]) -> list[int]:
        sample = rng.sample(scored, min(tournament_k, len(scored)))
        return min(sample, key=lambda item: item[0])[1]

    best_chrom = population[0]
    best_cost = eval_chrom(best_chrom)

    for gen in range(generations):
        scored = sorted(((eval_chrom(ch), ch) for ch in population), key=lambda x: x[0])
        if local_search_2opt and (gen % 25 == 0 or gen == generations - 1):
            # 对精英个体施加 2-opt 精修（Memetic GA）
            refined_top: list[tuple[float, list[int]]] = []
            for idx, (cost, ch) in enumerate(scored):
                if idx < max(2, elite_size):
                    imp = two_opt_improve([depot, *ch, depot], mat)[1:-1]
                    imp_cost = eval_chrom(imp)
                    if imp_cost < cost:
                        refined_top.append((imp_cost, imp))
                    else:
                        refined_top.append((cost, ch))
                else:
                    refined_top.append((cost, ch))
            scored = sorted(refined_top, key=lambda x: x[0])

        if scored[0][0] < best_cost:
            best_cost = scored[0][0]
            best_chrom = list(scored[0][1])

        best_history.append(best_cost)
        mean_history.append(statistics.mean(item[0] for item in scored))

        next_pop: list[list[int]] = [list(ch) for _, ch in scored[: min(elite_size, pop_size)]]
        while len(next_pop) < pop_size:
            p1 = tournament_pick(scored)
            p2 = tournament_pick(scored)
            if rng.random() < crossover_rate:
                child = order_crossover(p1, p2, rng)
            else:
                child = list(p1)
            if rng.random() < mutation_rate:
                child = _mutate(child, rng)
            next_pop.append(child)
        population = next_pop

    final_tour = (depot, *best_chrom, depot)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    label = "GA + 2-opt" if local_search_2opt else "Pure GA (OX)"
    return TSPResult(
        method=label,
        tour=final_tour,
        length_m=best_cost,
        elapsed_ms=elapsed_ms,
        best_history=tuple(best_history),
        mean_history=tuple(mean_history),
    )


def plot_tsp_comparison(output: Path | None = None, *, seed: int = 42, n_points: int = 30) -> None:
    """绘制 30 点 TSP 的 GA 收敛曲线与纯 GA / NN+2-opt / GA+2-opt 路线对比图。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt

    pts = generate_pv_fault_points(n=n_points, seed=seed)
    ga_pure = solve_tsp_ga(pts, pop_size=140, generations=350, seed=seed, local_search_2opt=False)
    nn_2opt = solve_tsp_nn_2opt(pts)
    ga_2opt = solve_tsp_ga(pts, pop_size=120, generations=350, seed=seed, local_search_2opt=True)

    ref_len = min(ga_pure.length_m, nn_2opt.length_m, ga_2opt.length_m)
    gap_pure = (ga_pure.length_m - ref_len) / ref_len * 100.0
    gap_nn = (nn_2opt.length_m - ref_len) / ref_len * 100.0
    gap_mem = (ga_2opt.length_m - ref_len) / ref_len * 100.0

    print(f"=== Week 3 TSP Benchmark ({n_points} points, seed={seed}) ===")
    print(f"{'Method':<16} {'Length (m)':>11} {'Gap vs Best':>13} {'Time (ms)':>11}")
    print("-" * 55)
    for res, gap in ((ga_pure, gap_pure), (nn_2opt, gap_nn), (ga_2opt, gap_mem)):
        print(f"{res.method:<16} {res.length_m:>11.2f} {gap:>12.2f}% {res.elapsed_ms:>11.1f}")

    fig, (ax_conv, ax_map) = plt.subplots(1, 2, figsize=(13.6, 5.8), layout="constrained")

    gens = range(1, len(ga_pure.best_history) + 1)
    ax_conv.plot(gens, ga_pure.mean_history, color="#93c5fd", linewidth=1.3, alpha=0.85, label="Pure GA population mean")
    ax_conv.plot(gens, ga_pure.best_history, color="#2563eb", linewidth=2.2, label=f"Pure GA best ({ga_pure.length_m:.1f} m, +{gap_pure:.1f}%)")
    ax_conv.plot(gens, ga_2opt.best_history, color="#059669", linewidth=2.2, label=f"GA + 2-opt best ({ga_2opt.length_m:.1f} m, +{gap_mem:.1f}%)")
    ax_conv.axhline(nn_2opt.length_m, color="#ea580c", linestyle="--", linewidth=1.6, label=f"NN + 2-opt ({nn_2opt.length_m:.1f} m, +{gap_nn:.1f}%)")
    ax_conv.set(
        xlabel="Generation",
        ylabel="Closed tour length (m)",
        title=f"GA Convergence on {n_points}-Point TSP (seed={seed})",
    )
    ax_conv.grid(True, color="#e2e8f0", linewidth=0.7)
    ax_conv.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncols=2, frameon=False, fontsize=8.5)

    # 右图：路径对比
    ax_map.plot(
        [pts[i][0] for i in ga_pure.tour],
        [pts[i][1] for i in ga_pure.tour],
        "--",
        color="#2563eb",
        linewidth=1.6,
        alpha=0.65,
        label=f"Pure GA ({ga_pure.length_m:.1f} m)",
    )
    ax_map.plot(
        [pts[i][0] for i in ga_2opt.tour],
        [pts[i][1] for i in ga_2opt.tour],
        "-",
        color="#059669",
        linewidth=2.4,
        label=f"GA + 2-opt ({ga_2opt.length_m:.1f} m)",
    )
    ax_map.scatter([p[0] for p in pts[1:]], [p[1] for p in pts[1:]], color="#334155", s=26, zorder=4, label="Fault points (29)")
    ax_map.plot(pts[0][0], pts[0][1], "o", color="#16a34a", markersize=10, zorder=5, label="Depot #0")
    for idx, (x, y) in enumerate(pts):
        ax_map.annotate(str(idx), (x, y), xytext=(3, 3), textcoords="offset points", fontsize=7.5, color="#475569")
    ax_map.set(
        xlabel="X (m)",
        ylabel="Y (m)",
        title=f"Closed Inspection Tours (Pure GA vs GA + 2-opt, Gap={gap_pure:.1f}%)",
    )
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.grid(True, color="#e2e8f0", linewidth=0.6)
    ax_map.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncols=2, frameon=False, fontsize=8.5)

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=160)
        plt.close(fig)
        print(f"Saved TSP convergence figure to {output}")
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Random seed for 30-point TSP.")
    parser.add_argument("--points", type=int, default=30, help="Number of inspection points including depot.")
    parser.add_argument("--save", type=Path, metavar="OUTPUT.png", help="Export TSP comparison figure as PNG.")
    args = parser.parse_args()
    plot_tsp_comparison(args.save, seed=args.seed, n_points=args.points)


if __name__ == "__main__":
    main()
