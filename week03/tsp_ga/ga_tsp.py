"""纯标准库手写遗传算法（GA）与 2-opt 局部搜索求解光伏故障复查 TSP。

本模块仅使用 Python 标准库（绘图延迟导入 Matplotlib），与《路径规划学习指南》
第七章（7.1 → 7.4）逐节对应，完整实现 30 点光伏故障复查闭合路径优化：
1. 7.1 编码、适应度与选择：固定起降点 ``depot``，对剩余巡检点排列编码，解码时首尾
   闭合；提供适应度函数 ``F(π) = 1 / L(π)``、锦标赛选择（Tournament Selection）与
   精英保留（Elitism），保证每代最优解单调不退化；
2. 7.2 顺序交叉（Order Crossover, OX）：原位保留父代 1 的连续子段，再从切点后按父代 2
   的环形相对顺序填满剩余槽位，严格保证合法排列（无重复、无遗漏）；
3. 7.3 变异算子、2-opt 局部搜索与 Gap% 评估：提供逆转变异（Inversion，推荐）与
   交换变异（Swap）、兼容对称/不对称矩阵的 2-opt 解交叉算子、多次随机起点 2-opt
   参考基准（Multi-start 2-opt）以及相对差距指标 ``Gap% = (L - L_ref) / L_ref * 100%``；
4. 7.4 验收自检：提供 ``verify_tsp_tour`` 闭合合法性校验与可视化对比出图。

在项目根目录运行：
    python -B -m week03.tsp_ga.ga_tsp
    python -B -m week03.tsp_ga.ga_tsp --save week03/outputs/tsp_ga_convergence.png
    python -B -m week03.tsp_ga.ga_tsp --mutation-mode inversion --mutation-rate 0.20 --generations 400
"""

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
from math import dist, isfinite
from pathlib import Path
import random
import statistics
import time


# 对照《路径规划学习指南》第七章，按 7.1 → 7.4 阅读：
# 7.1 排列编码、适应度与锦标赛选择；7.2 顺序交叉 OX；
# 7.3 逆转/交换变异、2-opt 解交叉与 Gap% 基准评估；7.4 合法性自检与对比出图。


Point2D = tuple[float, float]
_VALID_MUTATION_MODES = ("mixed", "inversion", "swap")


def _require_finite_float(
    name: str,
    value: float,
    *,
    min_value: float | None = None,
    max_value: float | None = None,
    strict_min: bool = False,
) -> float:
    """校验有限浮点数参数（拒绝 bool、NaN、Inf 与越界值）。"""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    out = float(value)
    if not isfinite(out):
        raise ValueError(f"{name} must be finite, got {value!r}")
    if min_value is not None:
        if strict_min and out <= min_value:
            raise ValueError(f"{name} must be > {min_value}, got {out}")
        if not strict_min and out < min_value:
            raise ValueError(f"{name} must be >= {min_value}, got {out}")
    if max_value is not None and out > max_value:
        raise ValueError(f"{name} must be <= {max_value}, got {out}")
    return out


def _require_int(name: str, value: int, *, min_value: int | None = None) -> int:
    """校验整数参数（拒绝 bool 与越界值）。"""
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an int, got {value!r}")
    if min_value is not None and value < min_value:
        raise ValueError(f"{name} must be >= {min_value}, got {value}")
    return value


@dataclass(frozen=True)
class TSPResult:
    """TSP 求解结果与每代收敛历程。"""

    method: str
    tour: tuple[int, ...]
    length_m: float
    elapsed_ms: float
    best_history: tuple[float, ...]
    mean_history: tuple[float, ...]


# =============================================================================
# 7.1 场景生成、排列编码、代价/适应度函数与闭合回路自检
# =============================================================================


def generate_pv_fault_points(
    n: int = 30,
    *,
    seed: int = 42,
    width: float = 300.0,
    height: float = 200.0,
    depot: Point2D = (0.0, 0.0),
) -> tuple[Point2D, ...]:
    """生成固定种子的 n 点光伏故障巡检坐标（索引 0 为起降点，其余 n-1 个为故障点）。"""
    n = _require_int("n", n, min_value=2)
    width = _require_finite_float("width", width, min_value=20.0)
    height = _require_finite_float("height", height, min_value=15.0)
    if len(depot) != 2:
        raise ValueError(f"depot must be a 2D coordinate, got {depot!r}")
    depot_pt: Point2D = (
        _require_finite_float("depot[0]", depot[0]),
        _require_finite_float("depot[1]", depot[1]),
    )
    rng = random.Random(seed)
    pts: list[Point2D] = [depot_pt]
    for _ in range(n - 1):
        pts.append(
            (round(rng.uniform(15.0, width), 2), round(rng.uniform(10.0, height), 2))
        )
    return tuple(pts)


def build_euclidean_matrix(points: Sequence[Point2D]) -> tuple[tuple[float, ...], ...]:
    """根据二维坐标列表构造 N×N 对称欧氏距离矩阵。"""
    if len(points) < 2:
        raise ValueError(f"points must contain at least 2 entries, got {len(points)}")
    coords: list[Point2D] = []
    for idx, pt in enumerate(points):
        if len(pt) != 2:
            raise ValueError(f"point[{idx}] must be a 2D coordinate, got {pt!r}")
        coords.append(
            (
                _require_finite_float(f"points[{idx}][0]", pt[0]),
                _require_finite_float(f"points[{idx}][1]", pt[1]),
            )
        )
    return tuple(tuple(dist(a, b) for b in coords) for a in coords)


def tour_length(tour: Sequence[int], dist_matrix: Sequence[Sequence[float]]) -> float:
    """计算闭合回路（如 [0, 5, 2, ..., 0]）的有向总代价 L(π)。"""
    if len(tour) < 2:
        return 0.0
    return sum(dist_matrix[a][b] for a, b in zip(tour, tour[1:]))


def tour_fitness(length_m: float) -> float:
    """对照 7.1：将路径总长映射为「越大越优」的适应度 F(π) = 1 / L(π)。

    注：在锦标赛选择与排序中，最大化 F(π) = 1 / L(π) 与最小化正数 L(π) 严格单调等价。
    """
    length_m = _require_finite_float("length_m", length_m, min_value=0.0, strict_min=True)
    return 1.0 / length_m


def compute_gap_percent(length_m: float, ref_length_m: float) -> float:
    """对照 7.3：计算相对参考基准的差距百分比 Gap% = (L - L_ref) / L_ref * 100%。"""
    length_m = _require_finite_float("length_m", length_m, min_value=0.0)
    ref_length_m = _require_finite_float(
        "ref_length_m", ref_length_m, min_value=0.0, strict_min=True
    )
    return (length_m - ref_length_m) / ref_length_m * 100.0


def verify_tsp_tour(
    tour: Sequence[int],
    n_points: int,
    *,
    depot: int = 0,
) -> tuple[bool, str]:
    """对照 7.4 自检清单：校验闭合 TSP 回路是否合法（首尾闭合、零重复、零遗漏）。"""
    n_points = _require_int("n_points", n_points, min_value=2)
    depot = _require_int("depot", depot, min_value=0)
    if depot >= n_points:
        return False, f"Depot {depot} out of range [0, {n_points - 1}]"
    if len(tour) != n_points + 1:
        return False, f"Expected closed tour of length {n_points + 1}, got {len(tour)}"
    if any(isinstance(node, bool) or not isinstance(node, int) for node in tour):
        return False, "Tour must contain integer node indices only"
    if tour[0] != depot or tour[-1] != depot:
        return False, f"Tour must start and end at depot {depot}, got ({tour[0]}, {tour[-1]})"
    visited = tour[:-1]
    expected = set(range(n_points))
    if set(visited) != expected:
        missing = sorted(expected - set(visited))
        extra = sorted(set(visited) - expected)
        return False, f"Tour coverage mismatch: missing={missing}, extra={extra}"
    return True, "OK"


# =============================================================================
# 7.2 顺序交叉（Order Crossover, OX）
# =============================================================================


def order_crossover(
    parent1: Sequence[int], parent2: Sequence[int], rng: random.Random
) -> list[int]:
    """对照 7.2 顺序交叉（OX）：在严格保持合法排列的前提下融合双亲基因。

    三步流程（闭区间 [left, right] 与笔记中半开区间 [cut1, cut2) 逻辑完全等价）：
    1. 切片段：在 parent1 上随机取两个切点 left <= right；
    2. 原位抄写：把 parent1[left : right + 1] 原封不动拷贝到子代相同槽位；
    3. 环形顺填：从 parent2 的 right + 1 位置开始环形扫描，跳过已继承基因，
       将其余基因按顺序从子代 right + 1 位置开始环形填入空槽。
    """
    size = len(parent1)
    if size != len(parent2):
        raise ValueError(f"parent1 and parent2 length mismatch: {size} vs {len(parent2)}")
    if size <= 2:
        return list(parent1)

    # Step 1 & 2: 切取父代 1 的连续子段并原位保留
    left, right = sorted(rng.sample(range(size), 2))
    child: list[int | None] = [None] * size
    child[left : right + 1] = parent1[left : right + 1]
    used = set(parent1[left : right + 1])

    # Step 3: 从第二刀之后（right + 1）环形扫描父代 2，依次填入子代剩余空槽
    fill_pos = (right + 1) % size
    for gene in list(parent2[right + 1 :]) + list(parent2[: right + 1]):
        if gene not in used:
            child[fill_pos] = gene
            fill_pos = (fill_pos + 1) % size
    return [g for g in child if g is not None]


# =============================================================================
# 7.3 变异算子（逆转 / 交换）、2-opt 局部搜索与多起点参考基准
# =============================================================================


def inversion_mutation(chrom: Sequence[int], rng: random.Random) -> list[int]:
    """对照 7.3 逆转变异（Inversion Mutation）：随机翻转一段子序列，几何等价于一次随机 2-opt。"""
    out = list(chrom)
    size = len(out)
    if size <= 1:
        return out
    i, j = sorted(rng.sample(range(size), 2))
    out[i : j + 1] = reversed(out[i : j + 1])
    return out


def swap_mutation(chrom: Sequence[int], rng: random.Random) -> list[int]:
    """对照 7.3 交换变异（Swap Mutation）：随机互换两个位置的巡检点，适合后期微调。"""
    out = list(chrom)
    size = len(out)
    if size <= 1:
        return out
    i, j = rng.sample(range(size), 2)
    out[i], out[j] = out[j], out[i]
    return out


def _mutate(chrom: Sequence[int], rng: random.Random, mutation_mode: str = "mixed") -> list[int]:
    """根据指定模式执行变异：inversion（逆转）、swap（交换）或 mixed（75% 逆转 + 25% 交换）。"""
    if mutation_mode == "inversion":
        return inversion_mutation(chrom, rng)
    if mutation_mode == "swap":
        return swap_mutation(chrom, rng)
    if rng.random() < 0.75:
        return inversion_mutation(chrom, rng)
    return swap_mutation(chrom, rng)


def two_opt_improve(
    tour: Sequence[int], dist_matrix: Sequence[Sequence[float]]
) -> list[int]:
    """对照 7.3 & 7.4：经典 2-opt 局部搜索（拆交叉边），同时兼容对称与不对称代价矩阵。

    几何原理：把边 (a->b) 与 (c->d) 拆开改连 (a->c) 与 (b->d)，等价于把子段 route[i..j]
    逆序翻转。对称矩阵下中间子段翻转后总长不变，可用 O(1) 增量公式快速比较；
    不对称矩阵下翻转会改变中间所有有向边方向，自动切换为完整子段代价校验以防劣化。
    """
    route = list(tour)
    n = len(route) - 1  # 不含末尾闭合回起点的节点
    if n < 3:
        return route

    mat_n = len(dist_matrix)
    is_symmetric = all(
        abs(dist_matrix[u][v] - dist_matrix[v][u]) <= 1e-9
        for u in range(mat_n)
        for v in range(u + 1, mat_n)
    )
    # 对称矩阵下 N=3 只有 1 条无向环（反转等价），可直接返回；不对称矩阵下需检查反转方向
    if n == 3 and is_symmetric:
        return route

    improved = True
    while improved:
        improved = False
        for i in range(1, n - 1):
            a, b = route[i - 1], route[i]
            for j in range(i + 1, n):
                c, d = route[j], route[j + 1]
                if is_symmetric:
                    # 对称欧氏 TSP：O(1) 局部增量比较拆掉的 2 条旧边与连上的 2 条新边
                    old_cost = dist_matrix[a][b] + dist_matrix[c][d]
                    new_cost = dist_matrix[a][c] + dist_matrix[b][d]
                else:
                    # 不对称代价矩阵：精确计算包含内部反转边的整段代价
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
    """统一将「二维坐标列表」或「N×N 距离矩阵」规范化并校验为有限非负方阵。"""
    if isinstance(points_or_matrix, (str, bytes)) or not isinstance(points_or_matrix, Sequence):
        raise ValueError("Input must be a sequence of (x, y) points or an N×N distance matrix")
    if not points_or_matrix:
        raise ValueError("Input must not be empty")
    n = len(points_or_matrix)
    if n < 2:
        raise ValueError(f"Input must contain at least 2 points/nodes, got {n}")
    for idx, row in enumerate(points_or_matrix):
        if isinstance(row, (str, bytes)) or not isinstance(row, Sequence):
            raise ValueError(f"Input row[{idx}] must be a sequence, got {row!r}")
    row_len = len(points_or_matrix[0])
    if any(len(row) != row_len for row in points_or_matrix):
        raise ValueError("All input rows/points must have the same length")

    def _validate_square(rows: Sequence[Sequence[float]]) -> tuple[tuple[float, ...], ...]:
        out: list[tuple[float, ...]] = []
        for r_idx, row in enumerate(rows):
            vals = tuple(
                _require_finite_float(f"dist_matrix[{r_idx}][{c_idx}]", v, min_value=0.0)
                for c_idx, v in enumerate(row)
            )
            out.append(vals)
        return tuple(out)

    if row_len == n and n != 2:
        return _validate_square(points_or_matrix)
    if row_len == 2 and n != 2:
        return build_euclidean_matrix(points_or_matrix)  # type: ignore[arg-type]
    if n == 2 and row_len == 2:
        # 2×2 歧义消解：仅当对角线均为 0 且两条非对角边严格为正数时视为 2×2 距离矩阵；
        # 从而避免 [(0.0, 0.0), (10.0, 0.0)] 这类位于坐标轴上的两点坐标被误判为矩阵。
        r0, r1 = points_or_matrix[0], points_or_matrix[1]
        if (
            all(not isinstance(v, bool) and isinstance(v, (int, float)) for v in (*r0, *r1))
            and r0[0] == 0.0
            and r1[1] == 0.0
            and r0[1] > 0.0
            and r1[0] > 0.0
        ):
            return _validate_square(points_or_matrix)
        return build_euclidean_matrix(points_or_matrix)  # type: ignore[arg-type]
    raise ValueError("Input must be either a sequence of (x, y) points or an N×N distance matrix")


def _nearest_neighbor_tour(mat: Sequence[Sequence[float]], depot: int) -> list[int]:
    """贪心最近邻构造一条从 depot 出发并闭合的初始回路。"""
    n = len(mat)
    unvisited = set(range(n))
    unvisited.remove(depot)
    route = [depot]
    while unvisited:
        cur = route[-1]
        nxt = min(unvisited, key=lambda j: mat[cur][j])
        route.append(nxt)
        unvisited.remove(nxt)
    route.append(depot)
    return route


def solve_tsp_nn_2opt(
    points_or_matrix: Sequence[Point2D] | Sequence[Sequence[float]],
    *,
    depot: int = 0,
) -> TSPResult:
    """最近邻构造 + 2-opt 局部搜索基线。"""
    mat = _normalize_matrix(points_or_matrix)
    n = len(mat)
    depot = _require_int("depot", depot, min_value=0)
    if depot >= n:
        raise ValueError(f"depot must be in [0, {n - 1}], got {depot}")

    t0 = time.perf_counter()
    route = _nearest_neighbor_tour(mat, depot)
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


def solve_tsp_multistart_2opt(
    points_or_matrix: Sequence[Point2D] | Sequence[Sequence[float]],
    *,
    depot: int = 0,
    restarts: int = 20,
    seed: int = 42,
) -> TSPResult:
    """对照 7.3：多起点 2-opt 参考基准 L_ref（1 次最近邻 + restarts-1 次随机排列起点取最优）。"""
    mat = _normalize_matrix(points_or_matrix)
    n = len(mat)
    depot = _require_int("depot", depot, min_value=0)
    if depot >= n:
        raise ValueError(f"depot must be in [0, {n - 1}], got {depot}")
    restarts = _require_int("restarts", restarts, min_value=1)

    t0 = time.perf_counter()
    rng = random.Random(seed)
    cities = [i for i in range(n) if i != depot]

    best_tour = two_opt_improve(_nearest_neighbor_tour(mat, depot), mat)
    best_len = tour_length(best_tour, mat)
    history: list[float] = [best_len]

    for _ in range(restarts - 1):
        perm = list(cities)
        rng.shuffle(perm)
        cand = two_opt_improve([depot, *perm, depot], mat)
        cand_len = tour_length(cand, mat)
        if cand_len < best_len:
            best_len = cand_len
            best_tour = cand
        history.append(best_len)

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return TSPResult(
        method=f"2-opt ({restarts}x)",
        tour=tuple(best_tour),
        length_m=best_len,
        elapsed_ms=elapsed_ms,
        best_history=tuple(history),
        mean_history=tuple(history),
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
    mutation_mode: str = "mixed",
    local_search_2opt: bool = False,
) -> TSPResult:
    """对照 7.1–7.3：手写遗传算法（锦标赛选择 + OX 交叉 + 逆转/交换变异 + 精英保留）求解闭合 TSP。

    当 ``local_search_2opt=True`` 时启用混合遗传算法（Memetic GA）：每隔若干代对精英
    个体顺手施加 2-opt 局部精修，显著加速收敛并压缩 Gap%。
    """
    mat = _normalize_matrix(points_or_matrix)
    n = len(mat)
    depot = _require_int("depot", depot, min_value=0)
    if depot >= n:
        raise ValueError(f"depot must be in [0, {n - 1}], got {depot}")
    pop_size = _require_int("pop_size", pop_size, min_value=4)
    generations = _require_int("generations", generations, min_value=1)
    crossover_rate = _require_finite_float(
        "crossover_rate", crossover_rate, min_value=0.0, max_value=1.0
    )
    mutation_rate = _require_finite_float(
        "mutation_rate", mutation_rate, min_value=0.0, max_value=1.0
    )
    elite_size = _require_int("elite_size", elite_size, min_value=1)
    if elite_size > pop_size:
        raise ValueError(f"elite_size ({elite_size}) must be <= pop_size ({pop_size})")
    tournament_k = _require_int("tournament_k", tournament_k, min_value=2)
    if mutation_mode not in _VALID_MUTATION_MODES:
        raise ValueError(
            f"mutation_mode must be one of {_VALID_MUTATION_MODES}, got {mutation_mode!r}"
        )

    t0 = time.perf_counter()
    rng = random.Random(seed)
    cities = [i for i in range(n) if i != depot]

    def eval_chrom(chrom: Sequence[int]) -> float:
        # 解码闭合回路 [depot, *chrom, depot]，累加相邻有向边长
        total = mat[depot][chrom[0]] + mat[chrom[-1]][depot]
        for a, b in zip(chrom, chrom[1:]):
            total += mat[a][b]
        return total

    # 初始化随机排列种群
    population: list[list[int]] = []
    for _ in range(pop_size):
        cand = list(cities)
        rng.shuffle(cand)
        population.append(cand)

    best_history: list[float] = []
    mean_history: list[float] = []

    def tournament_pick(scored: list[tuple[float, list[int]]]) -> list[int]:
        # 锦标赛选择：随机抓 k 条路线比武，路径最短（等价于适应度 F=1/L 最高）胜出
        sample = rng.sample(scored, min(tournament_k, len(scored)))
        return min(sample, key=lambda item: item[0])[1]

    best_chrom = list(population[0])
    best_cost = eval_chrom(best_chrom)

    for gen in range(generations):
        scored = sorted(((eval_chrom(ch), ch) for ch in population), key=lambda x: x[0])

        if local_search_2opt and (gen % 25 == 0 or gen == generations - 1):
            # 7.3 进阶（Memetic GA）：对精英个体顺手执行 2-opt 局部解交叉
            refined_top: list[tuple[float, list[int]]] = []
            top_k = max(2, elite_size)
            for idx, (cost, ch) in enumerate(scored):
                if idx < top_k:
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

        # 精英保留（Elitism）：直接拷贝前 elite_size 条最优染色体，保证收敛曲线单调不退化
        next_pop: list[list[int]] = [list(ch) for _, ch in scored[:elite_size]]
        while len(next_pop) < pop_size:
            p1 = tournament_pick(scored)
            p2 = tournament_pick(scored)
            if rng.random() < crossover_rate:
                child = order_crossover(p1, p2, rng)
            else:
                child = list(p1)
            if rng.random() < mutation_rate:
                child = _mutate(child, rng, mutation_mode=mutation_mode)
            next_pop.append(child)
        population = next_pop

    final_tour = (depot, *best_chrom, depot)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    label = "GA + 2-opt" if local_search_2opt else f"Pure GA ({mutation_mode})"
    return TSPResult(
        method=label,
        tour=final_tour,
        length_m=best_cost,
        elapsed_ms=elapsed_ms,
        best_history=tuple(best_history),
        mean_history=tuple(mean_history),
    )


# =============================================================================
# 7.4 验收自检与可视化对比出图
# =============================================================================


def plot_tsp_comparison(
    output: Path | None = None,
    *,
    seed: int = 42,
    n_points: int = 30,
    pop_size: int = 140,
    generations: int = 350,
    mutation_rate: float = 0.25,
    mutation_mode: str = "mixed",
    restarts: int = 20,
) -> None:
    """绘制 30 点 TSP 的 GA 收敛曲线、多起点 2-opt 参考线与路线对比图。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt

    pts = generate_pv_fault_points(n=n_points, seed=seed)
    ga_pure = solve_tsp_ga(
        pts,
        pop_size=pop_size,
        generations=generations,
        mutation_rate=mutation_rate,
        mutation_mode=mutation_mode,
        seed=seed,
        local_search_2opt=False,
    )
    nn_2opt = solve_tsp_nn_2opt(pts)
    ms_2opt = solve_tsp_multistart_2opt(pts, restarts=restarts, seed=seed)
    ga_2opt = solve_tsp_ga(
        pts,
        pop_size=min(pop_size, 120),
        generations=generations,
        mutation_rate=mutation_rate,
        mutation_mode=mutation_mode,
        seed=seed,
        local_search_2opt=True,
    )

    # 7.4 合法性硬断言：确保每条输出回路均闭合且恰访问全部巡检点一次
    for res in (ga_pure, nn_2opt, ms_2opt, ga_2opt):
        ok, msg = verify_tsp_tour(res.tour, n_points=n_points, depot=0)
        if not ok:
            raise AssertionError(f"{res.method} produced invalid tour: {msg}")

    # 7.3 参考基准 L_ref 取多起点 2-opt 与各基线中的最优者，按统一公式计算 Gap%
    ref_len = min(ga_pure.length_m, nn_2opt.length_m, ms_2opt.length_m, ga_2opt.length_m)
    rows = [
        (res, compute_gap_percent(res.length_m, ref_len), tour_fitness(res.length_m))
        for res in (ga_pure, nn_2opt, ms_2opt, ga_2opt)
    ]

    print(
        f"=== Week 3 TSP Benchmark ({n_points} points, seed={seed}, "
        f"pop={pop_size}, gen={generations}, mut={mutation_mode}@{mutation_rate:.2f}) ==="
    )
    print(f"{'Method':<20} {'Length (m)':>11} {'Fitness':>11} {'Gap vs L_ref':>13} {'Time (ms)':>11}")
    print("-" * 70)
    for res, gap, fit in rows:
        print(f"{res.method:<20} {res.length_m:>11.2f} {fit:>11.6f} {gap:>12.2f}% {res.elapsed_ms:>11.1f}")

    gap_pure = compute_gap_percent(ga_pure.length_m, ref_len)
    gap_nn = compute_gap_percent(nn_2opt.length_m, ref_len)
    gap_ms = compute_gap_percent(ms_2opt.length_m, ref_len)
    gap_mem = compute_gap_percent(ga_2opt.length_m, ref_len)

    fig, (ax_conv, ax_map) = plt.subplots(1, 2, figsize=(13.8, 5.9), layout="constrained")

    gens = range(1, len(ga_pure.best_history) + 1)
    ax_conv.plot(
        gens,
        ga_pure.mean_history,
        color="#93c5fd",
        linewidth=1.3,
        alpha=0.85,
        label="Pure GA population mean",
    )
    ax_conv.plot(
        gens,
        ga_pure.best_history,
        color="#2563eb",
        linewidth=2.2,
        label=f"Pure GA best ({ga_pure.length_m:.1f} m, +{gap_pure:.1f}%)",
    )
    ax_conv.plot(
        gens,
        ga_2opt.best_history,
        color="#059669",
        linewidth=2.2,
        label=f"GA + 2-opt best ({ga_2opt.length_m:.1f} m, +{gap_mem:.1f}%)",
    )
    ax_conv.axhline(
        ms_2opt.length_m,
        color="#dc2626",
        linestyle=":",
        linewidth=1.7,
        label=f"2-opt ({restarts}x) ref ({ms_2opt.length_m:.1f} m, +{gap_ms:.1f}%)",
    )
    ax_conv.axhline(
        nn_2opt.length_m,
        color="#ea580c",
        linestyle="--",
        linewidth=1.4,
        alpha=0.85,
        label=f"NN + 2-opt ({nn_2opt.length_m:.1f} m, +{gap_nn:.1f}%)",
    )
    ax_conv.set(
        xlabel="Generation",
        ylabel="Closed tour length (m)",
        title=f"GA Convergence on {n_points}-Point TSP (seed={seed}, L_ref={ref_len:.1f} m)",
    )
    ax_conv.grid(True, color="#e2e8f0", linewidth=0.7)
    ax_conv.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=2, frameon=False, fontsize=8.3)

    # 右图：Pure GA 与 GA + 2-opt 闭合巡检回路空间对比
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
    ax_map.scatter(
        [p[0] for p in pts[1:]],
        [p[1] for p in pts[1:]],
        color="#334155",
        s=26,
        zorder=4,
        label=f"Fault points ({n_points - 1})",
    )
    ax_map.plot(pts[0][0], pts[0][1], "o", color="#16a34a", markersize=10, zorder=5, label="Depot #0")
    for idx, (x, y) in enumerate(pts):
        ax_map.annotate(
            str(idx), (x, y), xytext=(3, 3), textcoords="offset points", fontsize=7.5, color="#475569"
        )
    ax_map.set(
        xlabel="X (m)",
        ylabel="Y (m)",
        title=f"Closed Inspection Tours (Pure GA vs GA + 2-opt, Gap={gap_pure:.1f}%)",
    )
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.grid(True, color="#e2e8f0", linewidth=0.6)
    ax_map.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=2, frameon=False, fontsize=8.3)

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=160)
        plt.close(fig)
        print(f"Saved TSP convergence figure to {output}")
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Random seed for TSP benchmark.")
    parser.add_argument("--points", type=int, default=30, help="Number of inspection points including depot.")
    parser.add_argument("--pop-size", type=int, default=140, help="GA population size.")
    parser.add_argument("--generations", type=int, default=350, help="Number of GA generations.")
    parser.add_argument("--mutation-rate", type=float, default=0.25, help="Mutation probability in [0, 1].")
    parser.add_argument(
        "--mutation-mode",
        choices=_VALID_MUTATION_MODES,
        default="mixed",
        help="Mutation operator: mixed (75%% inversion + 25%% swap), inversion, or swap.",
    )
    parser.add_argument("--restarts", type=int, default=20, help="Restarts for multi-start 2-opt reference L_ref.")
    parser.add_argument("--save", type=Path, metavar="OUTPUT.png", help="Export TSP comparison figure as PNG.")
    args = parser.parse_args()
    plot_tsp_comparison(
        args.save,
        seed=args.seed,
        n_points=args.points,
        pop_size=args.pop_size,
        generations=args.generations,
        mutation_rate=args.mutation_rate,
        mutation_mode=args.mutation_mode,
        restarts=args.restarts,
    )


if __name__ == "__main__":
    main()
