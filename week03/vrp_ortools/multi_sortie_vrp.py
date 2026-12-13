"""OR-Tools 多架次闭合巡检规划（VRP），支持单架次航程上限与不对称代价矩阵。

核心能力：
1. 100 点光伏故障多架次任务：每点恰好访问一次、各架次从起降点（Depot）出发并闭合、
   严格满足单架次最大航程上限，自动求最少必要架次数（架次数由实例与约束决定）。
2. 不对称代价矩阵接口（``cost[i][j] != cost[j][i]``）：内置 12 点山地坡度非线性爬升
   算例，验证「缓坡爬升 + 陡坡下降」严格优于反向「陡坡爬升 + 缓坡下降」，便于第 5 周
   直接接入三维山地能耗模型。
3. 不可行实例显式报告：对单点往返已超航程上限或架次上限不足的实例返回 ``feasible=False``
   及清晰原因，不静默截断。

注意：本模块延迟导入 ``ortools``，在未安装 ``ortools`` 的环境中导入本模块不会报错，
仅在调用 ``solve_multi_sortie_vrp`` 时需要 ``ortools``（如 Anaconda ``base`` 环境）。

在项目根目录运行（使用安装有 ortools 的 Anaconda Python）：
    D:\\environment\\anaconda3\\python.exe -B -m week03.vrp_ortools.multi_sortie_vrp
    D:\\environment\\anaconda3\\python.exe -B -m week03.vrp_ortools.multi_sortie_vrp --save week03/outputs/vrp_100pts_sorties.png
"""

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
from math import ceil, dist, floor, hypot
from pathlib import Path
import random
import time


Point2D = tuple[float, float]
Point3D = tuple[float, float, float]


@dataclass(frozen=True)
class VRPSortie:
    """单个闭合巡检架次。"""

    sortie_id: int
    nodes: tuple[int, ...]
    cost: float


@dataclass(frozen=True)
class VRPResult:
    """OR-Tools 多架次 VRP 求解结果。"""

    feasible: bool
    reason: str
    depot: int
    max_sortie_cost: float
    sorties: tuple[VRPSortie, ...]
    total_cost: float
    elapsed_ms: float


def route_cost(nodes: Sequence[int], cost_matrix: Sequence[Sequence[float]]) -> float:
    """按有向边精确计算单条航线的真实浮点累计代价。"""
    if len(nodes) < 2:
        return 0.0
    return sum(cost_matrix[a][b] for a, b in zip(nodes, nodes[1:]))


def generate_100pt_instance(
    *,
    n: int = 100,
    seed: int = 42,
    width: float = 500.0,
    height: float = 400.0,
) -> tuple[tuple[Point2D, ...], tuple[tuple[float, ...], ...]]:
    """生成固定种子的 100 点光伏巡检实例（起降点 0 位于场区中心）。"""
    if n < 2:
        raise ValueError(f"n must be >= 2, got {n}")
    rng = random.Random(seed)
    depot = (width * 0.5, height * 0.5)
    pts: list[Point2D] = [depot]
    for _ in range(n - 1):
        pts.append((round(rng.uniform(20.0, width - 20.0), 2), round(rng.uniform(20.0, height - 20.0), 2)))
    mat = tuple(tuple(dist(a, b) for b in pts) for a in pts)
    return tuple(pts), mat


def generate_asymmetric_slope_instance() -> tuple[
    tuple[Point3D, ...],
    tuple[tuple[float, ...], ...],
    tuple[tuple[float, ...], ...],
]:
    """构造 12 点山地斜坡环线算例，返回 (3D 点列表, 对称二维距离矩阵, 非对称爬升能耗矩阵)。

    地形设计：起降点 #0 在谷底 (0, 0, 0)；#1..#9 沿宽缓盘山路径从 0 m 缓步爬升至 45 m，
    #10..#11 沿短陡坡快速降至谷底。因陡坡爬升功率非线性激增，顺向「缓坡爬升 + 陡坡下降」
    的总能耗严格低于反向「陡坡爬升 + 缓坡下降」。
    """
    pts: tuple[Point3D, ...] = (
        (0.0, 0.0, 0.0),      # 0: 谷底起降点
        (45.0, 12.0, 4.0),    # 1
        (95.0, 28.0, 9.0),    # 2
        (140.0, 52.0, 14.0),  # 3
        (175.0, 88.0, 20.0),  # 4
        (190.0, 130.0, 26.0), # 5
        (165.0, 165.0, 32.0), # 6
        (120.0, 178.0, 38.0), # 7
        (75.0, 155.0, 43.0),  # 8
        (45.0, 115.0, 46.0),  # 9: 山顶
        (28.0, 62.0, 38.0),   # 10: 陡坡段上沿
        (14.0, 26.0, 22.0),   # 11: 陡坡段中腰（距谷底水平仅 ~29m，高差 22m）
    )

    n = len(pts)
    sym_rows: list[tuple[float, ...]] = []
    asym_rows: list[tuple[float, ...]] = []

    for i in range(n):
        sym_r: list[float] = []
        asym_r: list[float] = []
        x1, y1, z1 = pts[i]
        for j in range(n):
            if i == j:
                sym_r.append(0.0)
                asym_r.append(0.0)
                continue
            x2, y2, z2 = pts[j]
            d2 = hypot(x2 - x1, y2 - y1)
            dz = z2 - z1
            climb = max(0.0, dz)
            descent = max(0.0, -dz)
            # 非线性陡坡爬升能耗模型：坡度越陡，单位爬升额外惩罚越大
            energy_cost = (
                d2
                + 4.0 * climb
                + 25.0 * (climb * climb) / max(d2, 1.0)
                + 0.5 * descent
            )
            sym_r.append(d2)
            asym_r.append(energy_cost)
        sym_rows.append(tuple(sym_r))
        asym_rows.append(tuple(asym_r))

    return pts, tuple(sym_rows), tuple(asym_rows)


def solve_multi_sortie_vrp(
    cost_matrix: Sequence[Sequence[float]],
    *,
    depot: int = 0,
    max_sortie_cost: float,
    max_vehicles: int | None = None,
    scale: int = 100,
    time_limit_s: float = 4.0,
    fixed_vehicle_cost: float = 1000.0,
) -> VRPResult:
    """使用 OR-Tools 求解带单架次代价上限的闭合多架次 VRP（支持不对称代价矩阵）。"""
    n = len(cost_matrix)
    if n < 2 or any(len(row) != n for row in cost_matrix):
        raise ValueError("cost_matrix must be an N×N square matrix with N >= 2")
    if not (0 <= depot < n):
        raise ValueError(f"depot must be in [0, {n - 1}], got {depot}")
    if max_sortie_cost <= 0.0:
        raise ValueError(f"max_sortie_cost must be > 0, got {max_sortie_cost}")
    if scale < 1:
        raise ValueError(f"scale must be >= 1, got {scale}")

    t0 = time.perf_counter()

    # 1. 不可行预检：检查是否任意单点往返已超单架次上限
    for i in range(n):
        if i == depot:
            continue
        rt = float(cost_matrix[depot][i]) + float(cost_matrix[i][depot])
        if rt > max_sortie_cost + 1e-9:
            return VRPResult(
                feasible=False,
                reason=(
                    f"Node {i} minimum round-trip cost ({rt:.2f}) exceeds "
                    f"max_sortie_cost ({max_sortie_cost:.2f})"
                ),
                depot=depot,
                max_sortie_cost=max_sortie_cost,
                sorties=(),
                total_cost=0.0,
                elapsed_ms=(time.perf_counter() - t0) * 1000.0,
            )

    try:
        from ortools.constraint_solver import pywrapcp, routing_enums_pb2
    except ImportError as exc:
        raise ImportError(
            "ortools is required for solve_multi_sortie_vrp; run in Anaconda base "
            "(D:\\environment\\anaconda3\\python.exe) or install ortools."
        ) from exc

    # 使用 ceil(arc * scale) 与 floor(max * scale) 确保整数可行解在浮点下绝对不超限
    int_matrix = [
        [0 if i == j else int(ceil(float(cost_matrix[i][j]) * scale)) for j in range(n)]
        for i in range(n)
    ]
    int_max_cost = int(floor(max_sortie_cost * scale))
    if max_vehicles is not None and max_vehicles < 1:
        return VRPResult(
            feasible=False,
            reason=f"max_vehicles must be >= 1, got {max_vehicles}",
            depot=depot,
            max_sortie_cost=max_sortie_cost,
            sorties=(),
            total_cost=0.0,
            elapsed_ms=(time.perf_counter() - t0) * 1000.0,
        )

    def _attempt_solve(fleet_size: int):
        manager = pywrapcp.RoutingIndexManager(n, fleet_size, depot)
        routing = pywrapcp.RoutingModel(manager)

        def cost_callback(from_index: int, to_index: int) -> int:
            from_node = manager.IndexToNode(from_index)
            to_node = manager.IndexToNode(to_index)
            return int_matrix[from_node][to_node]

        transit_cb_idx = routing.RegisterTransitCallback(cost_callback)
        routing.SetArcCostEvaluatorOfAllVehicles(transit_cb_idx)
        routing.SetFixedCostOfAllVehicles(int(round(fixed_vehicle_cost * scale)))

        routing.AddDimension(
            transit_cb_idx,
            0,             # no slack
            int_max_cost,  # strict max cost per sortie
            True,          # start cumul to zero
            "SortieCost",
        )

        search_params = pywrapcp.DefaultRoutingSearchParameters()
        search_params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
        search_params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
        search_params.time_limit.FromMilliseconds(max(200, int(time_limit_s * 1000)))
        return manager, routing, routing.SolveWithParameters(search_params)

    # 未指定 max_vehicles 时先用紧凑启发式机队，若无解且小于 n-1 则自动放宽至 n-1 避免误判不可行
    if max_vehicles is not None:
        fleet_candidates = [max_vehicles]
    else:
        initial_fleet = min(n - 1, max(16, (n - 1) // 2))
        fleet_candidates = [initial_fleet] if initial_fleet == n - 1 else [initial_fleet, n - 1]

    manager = routing = solution = None
    num_vehicles = fleet_candidates[0]
    for cand_fleet in fleet_candidates:
        num_vehicles = cand_fleet
        manager, routing, solution = _attempt_solve(cand_fleet)
        if solution is not None:
            break

    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    if solution is None:
        return VRPResult(
            feasible=False,
            reason=(
                f"No feasible solution found within max_vehicles={num_vehicles}, "
                f"max_sortie_cost={max_sortie_cost:.2f}, time_limit={time_limit_s:.1f}s"
            ),
            depot=depot,
            max_sortie_cost=max_sortie_cost,
            sorties=(),
            total_cost=0.0,
            elapsed_ms=elapsed_ms,
        )

    sorties: list[VRPSortie] = []
    sortie_id = 1
    for vehicle_id in range(num_vehicles):
        index = routing.Start(vehicle_id)
        route_nodes: list[int] = []
        while not routing.IsEnd(index):
            route_nodes.append(manager.IndexToNode(index))
            index = solution.Value(routing.NextVar(index))
        route_nodes.append(manager.IndexToNode(index))
        if len(route_nodes) > 2:
            exact_cost = route_cost(route_nodes, cost_matrix)
            sorties.append(
                VRPSortie(sortie_id=sortie_id, nodes=tuple(route_nodes), cost=exact_cost)
            )
            sortie_id += 1

    return VRPResult(
        feasible=True,
        reason="",
        depot=depot,
        max_sortie_cost=max_sortie_cost,
        sorties=tuple(sorties),
        total_cost=sum(s.cost for s in sorties),
        elapsed_ms=elapsed_ms,
    )


def verify_vrp_solution(
    result: VRPResult,
    cost_matrix: Sequence[Sequence[float]],
    *,
    depot: int = 0,
    max_sortie_cost: float,
) -> tuple[bool, str]:
    """严格校验 VRP 解：每点恰访问一次、各架次闭合且真实浮点代价不超上限。"""
    if not result.feasible:
        return False, f"Result marked infeasible: {result.reason}"

    n = len(cost_matrix)
    visited: list[int] = []
    for s in result.sorties:
        if len(s.nodes) < 3:
            return False, f"Sortie {s.sortie_id} has fewer than 3 nodes: {s.nodes}"
        if s.nodes[0] != depot or s.nodes[-1] != depot:
            return False, f"Sortie {s.sortie_id} is not closed at depot {depot}"
        exact = route_cost(s.nodes, cost_matrix)
        if exact > max_sortie_cost + 1e-6:
            return False, f"Sortie {s.sortie_id} cost {exact:.3f} exceeds max {max_sortie_cost:.3f}"
        visited.extend(s.nodes[1:-1])

    expected = set(range(n)) - {depot}
    if len(visited) != len(expected) or set(visited) != expected:
        missing = expected - set(visited)
        duplicates = len(visited) - len(set(visited))
        return False, f"Visit coverage mismatch: missing={sorted(missing)}, duplicates={duplicates}"

    return True, "OK"


def plot_vrp_results(
    output: Path | None = None,
    *,
    seed: int = 42,
    max_sortie_cost: float = 900.0,
    time_limit_s: float = 4.0,
) -> None:
    """运行 100 点多架次 VRP、12 点山地不对称算例与不可行算例，并导出可视化对比图。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt

    pts, mat = generate_100pt_instance(seed=seed)
    res = solve_multi_sortie_vrp(
        mat, depot=0, max_sortie_cost=max_sortie_cost, time_limit_s=time_limit_s
    )
    ok, msg = verify_vrp_solution(res, mat, depot=0, max_sortie_cost=max_sortie_cost)

    print(f"=== Week 3 OR-Tools 100-Point Multi-Sortie VRP (seed={seed}, max={max_sortie_cost:.0f} m) ===")
    print(
        f"Feasible={res.feasible} | Verified={ok} ({msg}) | Sorties={len(res.sorties)} | "
        f"Total={res.total_cost:.2f} m | Time={res.elapsed_ms:.1f} ms"
    )
    for s in res.sorties:
        print(
            f"  Sortie {s.sortie_id}: {len(s.nodes) - 2:>2d} targets | "
            f"{s.cost:>6.2f} / {max_sortie_cost:.0f} m ({s.cost / max_sortie_cost * 100:.1f}%)"
        )

    # 不对称山地坡度算例对照
    _, sym_mat, asym_mat = generate_asymmetric_slope_instance()
    asym_res = solve_multi_sortie_vrp(asym_mat, depot=0, max_sortie_cost=2500.0, max_vehicles=1, time_limit_s=2.0)
    sym_res = solve_multi_sortie_vrp(sym_mat, depot=0, max_sortie_cost=2500.0, max_vehicles=1, time_limit_s=2.0)
    asym_tour = asym_res.sorties[0].nodes
    fwd_e = route_cost(asym_tour, asym_mat)
    rev_e = route_cost(tuple(reversed(asym_tour)), asym_mat)
    sym_tour = sym_res.sorties[0].nodes
    sym_e = min(route_cost(sym_tour, asym_mat), route_cost(tuple(reversed(sym_tour)), asym_mat))
    print("\n=== Asymmetric Slope VRP Verification (12-point hillside) ===")
    print(f"Asymmetric optimal tour : {asym_tour}")
    print(f"  Forward energy cost   : {fwd_e:.2f}")
    print(f"  Reversed energy cost  : {rev_e:.2f} (penalty +{(rev_e - fwd_e) / fwd_e * 100:.1f}%)")
    print(f"  2D-Euclidean baseline : {sym_e:.2f} (asymmetric saves {(sym_e - fwd_e) / sym_e * 100:.1f}%)")

    # 不可行实例检验
    infeas = solve_multi_sortie_vrp(mat, depot=0, max_sortie_cost=200.0, time_limit_s=1.0)
    print("\n=== Infeasible Instance Check (max_sortie=200 m) ===")
    print(f"Feasible={infeas.feasible} | Reason: {infeas.reason}")

    fig, (ax_map, ax_bar) = plt.subplots(
        1, 2, figsize=(14.0, 6.2), gridspec_kw={"width_ratios": [1.35, 1.0]}, layout="constrained"
    )

    palette = ["#2563eb", "#ea580c", "#059669", "#7c3aed", "#db2777", "#0891b2", "#ca8a04", "#4f46e5"]
    for idx, s in enumerate(res.sorties):
        col = palette[idx % len(palette)]
        xs = [pts[i][0] for i in s.nodes]
        ys = [pts[i][1] for i in s.nodes]
        ax_map.plot(
            xs,
            ys,
            "-o",
            color=col,
            linewidth=1.8,
            markersize=3.8,
            alpha=0.88,
            label=f"S{s.sortie_id}: {len(s.nodes) - 2} pts, {s.cost:.0f}m",
        )
    ax_map.plot(pts[0][0], pts[0][1], "D", color="#111827", markersize=9.5, zorder=7, label="Depot #0")
    ax_map.set(
        xlabel="X (m)",
        ylabel="Y (m)",
        title=f"OR-Tools 100-Point Multi-Sortie VRP (seed={seed}, {len(res.sorties)} sorties, total={res.total_cost:.0f} m)",
    )
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.grid(True, color="#e2e8f0", linewidth=0.6)
    ax_map.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncols=3, frameon=False, fontsize=8.3)

    # 右图：各架次航程利用率柱状图
    s_labels = [f"Sortie {s.sortie_id}\n({len(s.nodes) - 2} pts)" for s in res.sorties]
    s_costs = [s.cost for s in res.sorties]
    s_cols = [palette[i % len(palette)] for i in range(len(res.sorties))]
    bars = ax_bar.bar(range(len(res.sorties)), s_costs, color=s_cols, alpha=0.88, width=0.58)
    ax_bar.axhline(
        max_sortie_cost,
        color="#dc2626",
        linestyle="--",
        linewidth=1.5,
        label=f"Max sortie limit ({max_sortie_cost:.0f} m)",
    )
    for bar, val in zip(bars, s_costs):
        ax_bar.text(
            bar.get_x() + bar.get_width() / 2,
            val - 36.0,
            f"{val:.0f}m\n({val / max_sortie_cost * 100:.0f}%)",
            ha="center",
            va="top",
            fontsize=8.3,
            fontweight="bold",
            color="#ffffff",
        )
    ax_bar.set(
        xticks=range(len(res.sorties)),
        xticklabels=s_labels,
        ylabel="Sortie length (m)",
        ylim=(0, max_sortie_cost * 1.18),
        title=(
            f"Sortie Distance Utilization\n"
            f"(Asym slope check: fwd={fwd_e:.0f} vs rev={rev_e:.0f}, "
            f"-{(rev_e - fwd_e) / rev_e * 100:.0f}%)"
        ),
    )
    ax_bar.grid(axis="y", color="#e2e8f0", linewidth=0.7)
    ax_bar.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=1, frameon=False, fontsize=8.5)

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=160)
        plt.close(fig)
        print(f"\nSaved VRP multi-sortie figure to {output}")
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Random seed for 100-point VRP.")
    parser.add_argument("--max-sortie", type=float, default=900.0, help="Max cost per sortie (m).")
    parser.add_argument("--time-limit", type=float, default=4.0, help="OR-Tools search time limit (s).")
    parser.add_argument("--save", type=Path, metavar="OUTPUT.png", help="Export VRP figure as PNG.")
    args = parser.parse_args()
    plot_vrp_results(
        args.save,
        seed=args.seed,
        max_sortie_cost=args.max_sortie,
        time_limit_s=args.time_limit,
    )


if __name__ == "__main__":
    main()
