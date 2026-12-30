"""OR-Tools 大规模多架次闭合巡检规划（VRP），支持单架次航程上限与不对称代价矩阵。

本模块与《路径规划学习指南》第八章（8.1 → 8.4）逐节对应，完整覆盖山地光伏无人机
百点级多架次任务调度与有向能耗矩阵验证：
1. 8.1 VRP 建模三积木：``RoutingIndexManager``（规模/最大架次/起降点）、
   ``TransitCallback``（有向转移代价矩阵）与 ``AddDimension``（单架次航程上限 ``L_max``）；
2. 8.2 工程避坑三要素：
   - 整数缩放防越界：对边权用 ``ceil(cost * scale)``、对上限用 ``floor(L_max * scale)``，
     确保整数可行解在原始浮点矩阵下绝不超限；
   - 内部索引转换：回调中严格通过 ``manager.IndexToNode(...)`` 查表；
   - 不可行前置诊断：单点往返已超 ``L_max`` 或架次上限不足时明确返回 ``feasible=False`` 与原因；
3. 8.3 不对称代价矩阵与「线性高程守恒陷阱」验证：
   - 提供通用三维坡度/风场能耗矩阵构造器 ``build_slope_energy_matrix``；
   - 内置 4 点最小对照算例（展示纯线性高程差在单环闭合下的守恒现象，以及加入非线性陡坡
     爬升惩罚或高空风切变偏置后的正反方向代价差）与 12 点山地斜坡环线算例；
4. 8.4 验收自检与三联可视化：独立用原始浮点矩阵校验全覆盖、闭合与航程红线，并导出
   100 点多架次空间路线 + 架次利用率 + 12 点山地不对称方向对比三联图。

注意：本模块延迟导入 ``ortools`` 与 ``matplotlib``，在未安装 ``ortools`` 的环境中导入
本模块与调用场景/矩阵工具不会报错；仅在调用 ``solve_multi_sortie_vrp`` 时需要
``ortools``（如 Anaconda ``base`` 环境）。

在项目根目录运行（使用安装有 ortools 的 Anaconda Python）：
    D:\\environment\\anaconda3\\python.exe -B -m week03.vrp_ortools.multi_sortie_vrp
    D:\\environment\\anaconda3\\python.exe -B -m week03.vrp_ortools.multi_sortie_vrp --save week03/outputs/vrp_100pts_sorties.png
    D:\\environment\\anaconda3\\python.exe -B -m week03.vrp_ortools.multi_sortie_vrp --points 101 --max-sortie 900 --fixed-cost 1500
"""

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
from math import ceil, dist, floor, hypot, isfinite
from pathlib import Path
import random
import time


# 对照《路径规划学习指南》第八章，按 8.1 → 8.4 阅读：
# 8.1 建模三积木与数据结构；8.2 整数缩放、IndexToNode 与不可行预检；
# 8.3 不对称代价矩阵（线性守恒陷阱 vs 非线性陡坡/高空风切变）；8.4 浮点独立验收与出图。


Point2D = tuple[float, float]
Point3D = tuple[float, float, float]
# 为 OR-Tools 64 位整数累加保留充足安全余量，避免 SWIG / C++ 侧 int64 溢出
_INT64_SAFE_MAX = (1 << 62) - 1


def _require_finite_float(
    name: str,
    value: float,
    *,
    min_value: float | None = None,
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
    return out


def _require_int(name: str, value: int, *, min_value: int | None = None) -> int:
    """校验整数参数（拒绝 bool 与越界值）。"""
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an int, got {value!r}")
    if min_value is not None and value < min_value:
        raise ValueError(f"{name} must be >= {min_value}, got {value}")
    return value


@dataclass(frozen=True)
class VRPSortie:
    """单个闭合巡检架次（首尾均为起降点 depot，cost 为原始浮点精确累计代价）。"""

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
    """按有向边精确计算单条航线的真实浮点累计代价（兼容不对称矩阵）。"""
    if len(nodes) < 2:
        return 0.0
    return sum(cost_matrix[a][b] for a, b in zip(nodes, nodes[1:]))


# =============================================================================
# 8.1 & 8.3 基准场景生成与山地不对称能耗矩阵构造
# =============================================================================


def generate_100pt_instance(
    *,
    n: int = 100,
    seed: int = 42,
    width: float = 500.0,
    height: float = 400.0,
) -> tuple[tuple[Point2D, ...], tuple[tuple[float, ...], ...]]:
    """生成固定种子的多架次光伏巡检实例（索引 0 为场区中心起降点，其余 n-1 个为故障点）。"""
    n = _require_int("n", n, min_value=2)
    width = _require_finite_float("width", width, min_value=50.0)
    height = _require_finite_float("height", height, min_value=50.0)
    rng = random.Random(seed)
    depot = (width * 0.5, height * 0.5)
    pts: list[Point2D] = [depot]
    for _ in range(n - 1):
        pts.append(
            (
                round(rng.uniform(20.0, width - 20.0), 2),
                round(rng.uniform(20.0, height - 20.0), 2),
            )
        )
    mat = tuple(tuple(dist(a, b) for b in pts) for a in pts)
    return tuple(pts), mat


def build_slope_energy_matrix(
    points_3d: Sequence[Point3D],
    *,
    climb_weight: float = 4.0,
    descent_weight: float = 0.5,
    nonlinear_slope_weight: float = 25.0,
    wind_vector: Point2D = (0.0, 0.0),
    wind_weight: float = 0.0,
    altitude_wind_gain: float = 0.05,
) -> tuple[tuple[float, ...], ...]:
    """对照 8.3：根据三维点坐标构造有向山地能耗代价矩阵 ``cost[i][j]``。

    公式拆解：
    ``c(i -> j) = d_xy + α_up * Δz^+ + α_down * Δz^- + β_nl * (Δz^+)^2 / max(d_xy, 1) + wind_term``

    - 当 ``nonlinear_slope_weight = 0`` 且 ``wind_weight = 0`` 时，退化为纯线性高程差模型：
      虽然单边 ``cost[i][j] != cost[j][i]``，但任意闭合单环上 ``ΣΔz^+ == ΣΔz^-``，
      顺时针与逆时针总代价严格守恒（笔记 8.3 警示）；
    - 开启 ``nonlinear_slope_weight > 0``（陡坡爬升功率非线性激增）或 ``wind_weight > 0``
      （高空风切变放大后的顺/逆风偏置）后，单环正反方向出现显著能耗差。
    """
    n = len(points_3d)
    if n < 2:
        raise ValueError(f"points_3d must contain at least 2 points, got {n}")
    climb_weight = _require_finite_float("climb_weight", climb_weight, min_value=0.0)
    descent_weight = _require_finite_float("descent_weight", descent_weight, min_value=0.0)
    nonlinear_slope_weight = _require_finite_float(
        "nonlinear_slope_weight", nonlinear_slope_weight, min_value=0.0
    )
    wind_weight = _require_finite_float("wind_weight", wind_weight, min_value=0.0)
    altitude_wind_gain = _require_finite_float(
        "altitude_wind_gain", altitude_wind_gain, min_value=0.0
    )
    if len(wind_vector) != 2:
        raise ValueError(f"wind_vector must be a 2D vector, got {wind_vector!r}")
    wx = _require_finite_float("wind_vector[0]", wind_vector[0])
    wy = _require_finite_float("wind_vector[1]", wind_vector[1])

    pts: list[Point3D] = []
    for idx, pt in enumerate(points_3d):
        if len(pt) != 3:
            raise ValueError(f"points_3d[{idx}] must be (x, y, z), got {pt!r}")
        pts.append(
            (
                _require_finite_float(f"points_3d[{idx}][0]", pt[0]),
                _require_finite_float(f"points_3d[{idx}][1]", pt[1]),
                _require_finite_float(f"points_3d[{idx}][2]", pt[2]),
            )
        )

    rows: list[tuple[float, ...]] = []
    for i in range(n):
        row: list[float] = []
        x1, y1, z1 = pts[i]
        for j in range(n):
            if i == j:
                row.append(0.0)
                continue
            x2, y2, z2 = pts[j]
            dx = x2 - x1
            dy = y2 - y1
            d2 = hypot(dx, dy)
            dz = z2 - z1
            climb = max(0.0, dz)
            descent = max(0.0, -dz)

            # 1. 基础水平巡航 + 线性爬升/下降 + 非线性陡坡爬升额外能耗
            energy = (
                d2
                + climb_weight * climb
                + nonlinear_slope_weight * (climb * climb) / max(d2, 1.0)
                + descent_weight * descent
            )
            # 2. 可选山地高空风切变偏置（高海拔段风速更大，逆风增耗、顺风省电，保持边权非负）
            if wind_weight > 0.0 and d2 > 1e-9:
                z_mid = 0.5 * (z1 + z2)
                alt_factor = 1.0 + altitude_wind_gain * max(0.0, z_mid)
                headwind_proj = -(wx * dx + wy * dy) / d2  # 逆风为正、顺风为负
                energy = max(0.1 * d2, energy + wind_weight * d2 * alt_factor * headwind_proj)
            row.append(energy)
        rows.append(tuple(row))
    return tuple(rows)


def generate_4pt_asymmetry_demo() -> tuple[
    tuple[Point3D, ...],
    tuple[tuple[float, ...], ...],
    tuple[tuple[float, ...], ...],
    tuple[tuple[float, ...], ...],
]:
    """对照 8.3：构造 4 点最小算例（Depot / Low / Mid / High）验证线性守恒陷阱与不对称偏置。

    返回 ``(pts_3d, linear_mat, nonlinear_mat, wind_mat)``：
    - ``linear_mat``：纯线性高程差，闭合单环正反总和严格相等；
    - ``nonlinear_mat``：加入陡坡非线性爬升惩罚，缓爬陡降严格优于陡爬缓降；
    - ``wind_mat``：纯线性高程 + 山地高空风切变，正反方向因高处顺/逆风差异产生明显能耗差。
    """
    pts: tuple[Point3D, ...] = (
        (0.0, 0.0, 0.0),     # 0: Depot（谷底）
        (60.0, 0.0, 6.0),    # 1: Low（缓坡起段）
        (110.0, 45.0, 18.0), # 2: Mid（半山腰）
        (30.0, 40.0, 32.0),  # 3: High（山顶，回谷底段水平短、落差大）
    )
    linear_mat = build_slope_energy_matrix(pts, nonlinear_slope_weight=0.0)
    nonlinear_mat = build_slope_energy_matrix(pts, nonlinear_slope_weight=25.0)
    wind_mat = build_slope_energy_matrix(
        pts,
        nonlinear_slope_weight=0.0,
        wind_vector=(1.0, 0.0),
        wind_weight=0.18,
        altitude_wind_gain=0.06,
    )
    return pts, linear_mat, nonlinear_mat, wind_mat


def generate_asymmetric_slope_instance() -> tuple[
    tuple[Point3D, ...],
    tuple[tuple[float, ...], ...],
    tuple[tuple[float, ...], ...],
]:
    """构造 12 点山地斜坡环线算例，返回 ``(3D 点列表, 对称二维距离矩阵, 非对称爬升能耗矩阵)``。

    地形设计：起降点 #0 在谷底 (0, 0, 0)；#1..#9 沿宽缓盘山路径从 0 m 缓步爬升至 46 m，
    #10..#11 沿短陡坡快速降至谷底。因陡坡爬升功率非线性激增，顺向「缓坡爬升 + 陡坡下降」
    的总能耗严格低于反向「陡坡爬升 + 缓坡下降」。
    """
    pts: tuple[Point3D, ...] = (
        (0.0, 0.0, 0.0),       # 0: 谷底起降点
        (45.0, 12.0, 4.0),     # 1
        (95.0, 28.0, 9.0),     # 2
        (140.0, 52.0, 14.0),   # 3
        (175.0, 88.0, 20.0),   # 4
        (190.0, 130.0, 26.0),  # 5
        (165.0, 165.0, 32.0),  # 6
        (120.0, 178.0, 38.0),  # 7
        (75.0, 155.0, 43.0),   # 8
        (45.0, 115.0, 46.0),   # 9: 山顶
        (28.0, 62.0, 38.0),    # 10: 陡坡段上沿
        (14.0, 26.0, 22.0),    # 11: 陡坡段中腰（距谷底水平仅 ~29m，高差 22m）
    )

    sym_mat = build_slope_energy_matrix(
        pts, climb_weight=0.0, descent_weight=0.0, nonlinear_slope_weight=0.0
    )
    asym_mat = build_slope_energy_matrix(
        pts, climb_weight=4.0, descent_weight=0.5, nonlinear_slope_weight=25.0
    )
    return pts, sym_mat, asym_mat


# =============================================================================
# 8.1 & 8.2 OR-Tools 多架次 VRP 核心求解器
# =============================================================================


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
    """对照 8.1–8.2：使用 Google OR-Tools 求解带单架次代价上限的闭合多架次 VRP。

    原生支持不对称有向代价矩阵 ``cost_matrix[i][j] != cost_matrix[j][i]``。
    """
    n = len(cost_matrix)
    if n < 2 or any(len(row) != n for row in cost_matrix):
        raise ValueError("cost_matrix must be an N×N square matrix with N >= 2")
    depot = _require_int("depot", depot, min_value=0)
    if depot >= n:
        raise ValueError(f"depot must be in [0, {n - 1}], got {depot}")
    max_sortie_cost = _require_finite_float(
        "max_sortie_cost", max_sortie_cost, min_value=0.0, strict_min=True
    )
    scale = _require_int("scale", scale, min_value=1)
    time_limit_s = _require_finite_float(
        "time_limit_s", time_limit_s, min_value=0.0, strict_min=True
    )
    fixed_vehicle_cost = _require_finite_float(
        "fixed_vehicle_cost", fixed_vehicle_cost, min_value=0.0
    )
    if max_vehicles is not None:
        max_vehicles = _require_int("max_vehicles", max_vehicles)

    # 严格校验代价矩阵每个元素均为有限非负数，避免 NaN / 负边权引发求解器异常
    clean_matrix: list[list[float]] = []
    for r_idx, row in enumerate(cost_matrix):
        clean_row = [
            _require_finite_float(f"cost_matrix[{r_idx}][{c_idx}]", val, min_value=0.0)
            for c_idx, val in enumerate(row)
        ]
        clean_matrix.append(clean_row)

    t0 = time.perf_counter()

    # 【8.2 避坑点 3：不可行前置诊断】
    # 若任意单个巡检点从起降点往返一次就已超过 L_max，直接返回不可行报告，无需浪费求解时间
    for i in range(n):
        if i == depot:
            continue
        rt = clean_matrix[depot][i] + clean_matrix[i][depot]
        if rt > max_sortie_cost:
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

    # 【8.2 避坑点 1：整数缩放上下界校验】
    # 边权向上取整 ceil(c * scale)、航程上限向下取整 floor(L_max * scale)，
    # 同时检查下界（避免上限被截断成 0）与上界（防止超出 OR-Tools int64 范围）。
    if max_sortie_cost * scale > _INT64_SAFE_MAX:
        raise ValueError(
            f"max_sortie_cost * scale ({max_sortie_cost * scale:.3e}) exceeds safe int64 limit"
        )
    if fixed_vehicle_cost * scale > _INT64_SAFE_MAX:
        raise ValueError(
            f"fixed_vehicle_cost * scale ({fixed_vehicle_cost * scale:.3e}) exceeds safe int64 limit"
        )
    int_max_cost = int(floor(max_sortie_cost * scale))
    if int_max_cost < 1:
        raise ValueError(
            f"max_sortie_cost * scale ({max_sortie_cost * scale:.6g}) truncates to 0; increase scale"
        )
    int_matrix: list[list[int]] = []
    for i in range(n):
        int_row: list[int] = []
        for j in range(n):
            if i == j:
                int_row.append(0)
                continue
            scaled_arc = clean_matrix[i][j] * scale
            if scaled_arc > _INT64_SAFE_MAX:
                raise ValueError(
                    f"cost_matrix[{i}][{j}] * scale ({scaled_arc:.3e}) exceeds safe int64 limit"
                )
            int_row.append(int(ceil(scaled_arc)))
        int_matrix.append(int_row)

    try:
        from ortools.constraint_solver import pywrapcp, routing_enums_pb2
    except ImportError as exc:
        raise ImportError(
            "ortools is required for solve_multi_sortie_vrp; run in Anaconda base "
            "(D:\\environment\\anaconda3\\python.exe) or install ortools."
        ) from exc

    def _attempt_solve(fleet_size: int):
        # 积木 1：RoutingIndexManager —— 管理节点数、最大架次上限与起降点编号
        manager = pywrapcp.RoutingIndexManager(n, fleet_size, depot)
        routing = pywrapcp.RoutingModel(manager)

        # 积木 2：TransitCallback —— 【8.2 避坑点 2】必须用 IndexToNode 转换内部索引！
        # 且严格按 [from_node][to_node] 顺序取值以原生支持不对称有向图。
        def cost_callback(from_index: int, to_index: int) -> int:
            from_node = manager.IndexToNode(from_index)
            to_node = manager.IndexToNode(to_index)
            return int_matrix[from_node][to_node]

        transit_cb_idx = routing.RegisterTransitCallback(cost_callback)
        routing.SetArcCostEvaluatorOfAllVehicles(transit_cb_idx)
        # 8.2 小技巧：为每次起飞附加固定起降代价，引导求解器优先减少换电池/架次数
        routing.SetFixedCostOfAllVehicles(int(round(fixed_vehicle_cost * scale)))

        # 积木 3：AddDimension —— 为每架次绑定累计航程里程表，强约束落地读数 <= int_max_cost
        routing.AddDimension(
            transit_cb_idx,
            0,             # slack_max=0: 不允许原地空耗里程
            int_max_cost,  # capacity: 单架次硬上限 L_max
            True,          # fix_start_cumul_to_zero: 起飞时里程表归零
            "SortieCost",
        )

        # 配置启发式初解 + 引导局部搜索（GLS 专门用于跳出多架次局部最优）
        search_params = pywrapcp.DefaultRoutingSearchParameters()
        search_params.first_solution_strategy = (
            routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
        )
        search_params.local_search_metaheuristic = (
            routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
        )
        search_params.time_limit.FromMilliseconds(max(200, int(time_limit_s * 1000)))
        return manager, routing, routing.SolveWithParameters(search_params)

    # 未指定 max_vehicles 时先用紧凑启发式机队提速；若无解则自动放宽至 n-1（最多每点一架次）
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

    # 提取全部非空架次（仅保留至少访问 1 个故障点的架次），并用原始浮点矩阵独立核算真实代价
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
            exact_cost = route_cost(route_nodes, clean_matrix)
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


# =============================================================================
# 8.4 独立浮点验收校验与三联可视化对比图
# =============================================================================


def verify_vrp_solution(
    result: VRPResult,
    cost_matrix: Sequence[Sequence[float]],
    *,
    depot: int = 0,
    max_sortie_cost: float,
) -> tuple[bool, str]:
    """对照 8.4 验收自检清单：校验全覆盖、闭合性、字段一致性以及原始浮点代价严格 <= L_max。"""
    if not result.feasible:
        return False, f"Result marked infeasible: {result.reason}"

    n = len(cost_matrix)
    if n < 2 or any(len(row) != n for row in cost_matrix):
        return False, "cost_matrix must be an N×N square matrix with N >= 2"
    if isinstance(depot, bool) or not isinstance(depot, int) or not (0 <= depot < n):
        return False, f"Invalid depot index: {depot!r}"
    if (
        isinstance(max_sortie_cost, bool)
        or not isinstance(max_sortie_cost, (int, float))
        or not isfinite(float(max_sortie_cost))
        or float(max_sortie_cost) <= 0.0
    ):
        return False, f"Invalid max_sortie_cost: {max_sortie_cost!r}"
    if result.depot != depot:
        return False, f"Result depot {result.depot} does not match expected depot {depot}"

    visited: list[int] = []
    exact_total = 0.0
    for s in result.sorties:
        if len(s.nodes) < 3:
            return False, f"Sortie {s.sortie_id} has fewer than 3 nodes: {s.nodes}"
        if any(
            isinstance(node, bool) or not isinstance(node, int) or not (0 <= node < n)
            for node in s.nodes
        ):
            return False, f"Sortie {s.sortie_id} contains invalid node index: {s.nodes}"
        if s.nodes[0] != depot or s.nodes[-1] != depot:
            return False, f"Sortie {s.sortie_id} is not closed at depot {depot}"

        exact = 0.0
        for a, b in zip(s.nodes, s.nodes[1:]):
            edge_cost = cost_matrix[a][b]
            if (
                isinstance(edge_cost, bool)
                or not isinstance(edge_cost, (int, float))
                or not isfinite(float(edge_cost))
                or float(edge_cost) < 0.0
            ):
                return False, f"Invalid edge cost cost_matrix[{a}][{b}]={edge_cost!r}"
            exact += float(edge_cost)
        if exact > float(max_sortie_cost) + 1e-6:
            return False, f"Sortie {s.sortie_id} cost {exact:.3f} exceeds max {max_sortie_cost:.3f}"
        if (
            isinstance(s.cost, bool)
            or not isinstance(s.cost, (int, float))
            or not isfinite(float(s.cost))
            or abs(float(s.cost) - exact) > 1e-6
        ):
            return False, f"Sortie {s.sortie_id} reported cost {s.cost!r} mismatches exact {exact:.6f}"
        exact_total += exact
        visited.extend(s.nodes[1:-1])

    if (
        isinstance(result.total_cost, bool)
        or not isinstance(result.total_cost, (int, float))
        or not isfinite(float(result.total_cost))
        or abs(float(result.total_cost) - exact_total) > 1e-6
    ):
        return False, f"Reported total_cost {result.total_cost!r} mismatches exact {exact_total:.6f}"

    expected = set(range(n)) - {depot}
    if len(visited) != len(expected) or set(visited) != expected:
        missing = expected - set(visited)
        duplicates = len(visited) - len(set(visited))
        return False, f"Visit coverage mismatch: missing={sorted(missing)}, duplicates={duplicates}"

    return True, "OK"


def plot_vrp_results(
    output: Path | None = None,
    *,
    n_points: int = 100,
    seed: int = 42,
    max_sortie_cost: float = 900.0,
    max_vehicles: int | None = None,
    fixed_vehicle_cost: float = 1000.0,
    scale: int = 100,
    time_limit_s: float = 4.0,
) -> None:
    """运行多架次 VRP、4 点守恒陷阱对照、12 点山地不对称算例与不可行检验，并导出三联对比图。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt

    pts, mat = generate_100pt_instance(n=n_points, seed=seed)
    res = solve_multi_sortie_vrp(
        mat,
        depot=0,
        max_sortie_cost=max_sortie_cost,
        max_vehicles=max_vehicles,
        fixed_vehicle_cost=fixed_vehicle_cost,
        scale=scale,
        time_limit_s=time_limit_s,
    )
    ok, msg = verify_vrp_solution(res, mat, depot=0, max_sortie_cost=max_sortie_cost)

    print(
        f"=== Week 3 OR-Tools {n_points}-Node Multi-Sortie VRP "
        f"(seed={seed}, max={max_sortie_cost:.0f} m, fixed_cost={fixed_vehicle_cost:.0f}) ==="
    )
    print(
        f"Feasible={res.feasible} | Verified={ok} ({msg}) | Sorties={len(res.sorties)} | "
        f"Total={res.total_cost:.2f} m | Time={res.elapsed_ms:.1f} ms"
    )
    for s in res.sorties:
        print(
            f"  Sortie {s.sortie_id}: {len(s.nodes) - 2:>2d} targets | "
            f"{s.cost:>6.2f} / {max_sortie_cost:.0f} m ({s.cost / max_sortie_cost * 100:.1f}%)"
        )

    # 8.3 最小 4 点线性高程守恒陷阱 vs 非线性陡坡 / 高空风切变对照
    _, lin_4, nl_4, wind_4 = generate_4pt_asymmetry_demo()
    cw_4 = (0, 1, 2, 3, 0)
    ccw_4 = tuple(reversed(cw_4))
    print("\n=== Chapter 8.3: 4-Point Closed-Loop Conservation vs Asymmetry Check ===")
    print(
        f"  Pure linear elevation : CW={route_cost(cw_4, lin_4):.2f} vs "
        f"CCW={route_cost(ccw_4, lin_4):.2f} (diff={abs(route_cost(cw_4, lin_4) - route_cost(ccw_4, lin_4)):.2f}, conserved!)"
    )
    print(
        f"  Nonlinear steep climb : CW={route_cost(cw_4, nl_4):.2f} vs "
        f"CCW={route_cost(ccw_4, nl_4):.2f} (diff={abs(route_cost(cw_4, nl_4) - route_cost(ccw_4, nl_4)):.2f})"
    )
    print(
        f"  Altitude wind shear   : CW={route_cost(cw_4, wind_4):.2f} vs "
        f"CCW={route_cost(ccw_4, wind_4):.2f} (diff={abs(route_cost(cw_4, wind_4) - route_cost(ccw_4, wind_4)):.2f})"
    )

    # 12 点山地斜坡不对称算例对照
    slope_pts, sym_mat, asym_mat = generate_asymmetric_slope_instance()
    asym_res = solve_multi_sortie_vrp(
        asym_mat, depot=0, max_sortie_cost=2500.0, max_vehicles=1, time_limit_s=2.0
    )
    sym_res = solve_multi_sortie_vrp(
        sym_mat, depot=0, max_sortie_cost=2500.0, max_vehicles=1, time_limit_s=2.0
    )
    asym_tour = asym_res.sorties[0].nodes
    fwd_e = route_cost(asym_tour, asym_mat)
    rev_e = route_cost(tuple(reversed(asym_tour)), asym_mat)
    sym_tour = sym_res.sorties[0].nodes
    sym_e = min(route_cost(sym_tour, asym_mat), route_cost(tuple(reversed(sym_tour)), asym_mat))
    print("\n=== Asymmetric Slope VRP Verification (12-point hillside) ===")
    print(f"Asymmetric optimal tour : {asym_tour}")
    print(f"  Forward energy cost   : {fwd_e:.2f}")
    print(f"  Reversed energy cost  : {rev_e:.2f} (penalty +{(rev_e - fwd_e) / fwd_e * 100:.1f}%)")
    print(
        f"  2D-Euclidean baseline : {sym_e:.2f} (asymmetric saves {(sym_e - fwd_e) / sym_e * 100:.1f}%)"
    )

    # 不可行实例检验
    infeas = solve_multi_sortie_vrp(mat, depot=0, max_sortie_cost=200.0, time_limit_s=1.0)
    print("\n=== Infeasible Instance Check (max_sortie=200 m) ===")
    print(f"Feasible={infeas.feasible} | Reason: {infeas.reason}")

    # 导出 1×3 三联图：左=100点多架次路线，中=架次航程利用率，右=12点山地不对称方向可视化
    fig, (ax_map, ax_bar, ax_asym) = plt.subplots(
        1,
        3,
        figsize=(17.2, 5.9),
        gridspec_kw={"width_ratios": [1.32, 0.95, 1.12]},
        layout="constrained",
    )

    palette = ["#2563eb", "#ea580c", "#059669", "#7c3aed", "#db2777", "#0891b2", "#ca8a04", "#4f46e5"]
    if res.feasible:
        for idx, s in enumerate(res.sorties):
            col = palette[idx % len(palette)]
            xs = [pts[i][0] for i in s.nodes]
            ys = [pts[i][1] for i in s.nodes]
            ax_map.plot(
                xs,
                ys,
                "-o",
                color=col,
                linewidth=1.7,
                markersize=3.6,
                alpha=0.88,
                label=f"S{s.sortie_id}: {len(s.nodes) - 2} pts, {s.cost:.0f}m",
            )
    ax_map.plot(pts[0][0], pts[0][1], "D", color="#111827", markersize=9.2, zorder=7, label="Depot #0")
    ax_map.set(
        xlabel="X (m)",
        ylabel="Y (m)",
        title=(
            f"OR-Tools {n_points}-Node Multi-Sortie VRP\n"
            f"(seed={seed}, {len(res.sorties)} sorties, total={res.total_cost:.0f} m)"
        ),
    )
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.grid(True, color="#e2e8f0", linewidth=0.6)
    ax_map.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=2, frameon=False, fontsize=8.0)

    # 中图：各架次航程利用率柱状图
    s_labels = [f"S{s.sortie_id}\n({len(s.nodes) - 2}p)" for s in res.sorties]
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
            val - max_sortie_cost * 0.045,
            f"{val:.0f}m\n({val / max_sortie_cost * 100:.0f}%)",
            ha="center",
            va="top",
            fontsize=8.0,
            fontweight="bold",
            color="#ffffff",
        )
    ax_bar.set(
        xticks=range(len(res.sorties)),
        xticklabels=s_labels,
        ylabel="Sortie length (m)",
        ylim=(0, max_sortie_cost * 1.18),
        title="Sortie Distance Utilization",
    )
    ax_bar.grid(axis="y", color="#e2e8f0", linewidth=0.7)
    ax_bar.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=1, frameon=False, fontsize=8.3)

    # 右图：12 点山地不对称算例（高程着色 + 有向箭头展示缓坡爬升/陡坡下降最优方向）
    s_xs = [p[0] for p in slope_pts]
    s_ys = [p[1] for p in slope_pts]
    s_zs = [p[2] for p in slope_pts]
    sc = ax_asym.scatter(
        s_xs, s_ys, c=s_zs, cmap="terrain", s=64, edgecolors="#1e293b", linewidths=0.9, zorder=5
    )
    for u, v in zip(asym_tour, asym_tour[1:]):
        x1, y1, z1 = slope_pts[u]
        x2, y2, z2 = slope_pts[v]
        # 爬升段蓝色、下降段翠绿，直观区分「缓坡爬升」与「陡坡下降」
        seg_color = "#2563eb" if z2 >= z1 else "#059669"
        ax_asym.annotate(
            "",
            xy=(x2, y2),
            xytext=(x1, y1),
            arrowprops=dict(arrowstyle="->", color=seg_color, lw=2.0, shrinkA=6, shrinkB=6),
            zorder=4,
        )
    for idx, (x, y, z) in enumerate(slope_pts):
        offset = (4, -11) if idx in (0, 1, 2, 3) else (5, 4)
        ax_asym.annotate(
            f"#{idx}({z:.0f}m)",
            (x, y),
            xytext=offset,
            textcoords="offset points",
            fontsize=7.2,
            color="#334155",
        )
    ax_asym.plot(slope_pts[0][0], slope_pts[0][1], "D", color="#111827", markersize=8.5, zorder=6)
    cbar = fig.colorbar(sc, ax=ax_asym, fraction=0.046, pad=0.03)
    cbar.set_label("Elevation z (m)", fontsize=8.0)
    # 借两条不可见句柄清晰标注爬升/下降箭头含义
    ax_asym.plot([], [], color="#2563eb", lw=2.0, label=f"Gentle climb (opt fwd={fwd_e:.0f})")
    ax_asym.plot([], [], color="#059669", lw=2.0, label=f"Steep descent (rev={rev_e:.0f}, +{(rev_e - fwd_e) / fwd_e * 100:.0f}%)")
    ax_asym.set(
        xlabel="X (m)",
        ylabel="Y (m)",
        xlim=(-12, 224),
        ylim=(-18, 192),
        title="Asymmetric Hillside Direction\n(Gentle Climb + Steep Descent)",
    )
    ax_asym.set_aspect("equal", adjustable="box")
    ax_asym.grid(True, color="#e2e8f0", linewidth=0.6)
    ax_asym.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=1, frameon=False, fontsize=8.0)

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=160)
        plt.close(fig)
        print(f"\nSaved VRP multi-sortie figure to {output}")
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--points", type=int, default=100, help="Total nodes including depot (default: 100).")
    parser.add_argument("--seed", type=int, default=42, help="Random seed for multi-sortie VRP.")
    parser.add_argument("--max-sortie", type=float, default=900.0, help="Max cost per sortie (m).")
    parser.add_argument("--max-vehicles", type=int, default=None, help="Optional upper bound on sortie count.")
    parser.add_argument("--fixed-cost", type=float, default=1000.0, help="Fixed launch cost per sortie to minimize sortie count.")
    parser.add_argument("--scale", type=int, default=100, help="Integer scaling factor for OR-Tools arc costs.")
    parser.add_argument("--time-limit", type=float, default=4.0, help="OR-Tools search time limit (s).")
    parser.add_argument("--save", type=Path, metavar="OUTPUT.png", help="Export VRP figure as PNG.")
    args = parser.parse_args()
    plot_vrp_results(
        args.save,
        n_points=args.points,
        seed=args.seed,
        max_sortie_cost=args.max_sortie,
        max_vehicles=args.max_vehicles,
        fixed_vehicle_cost=args.fixed_cost,
        scale=args.scale,
        time_limit_s=args.time_limit,
    )


if __name__ == "__main__":
    main()
