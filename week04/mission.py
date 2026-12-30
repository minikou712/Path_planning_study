"""山地光伏故障点巡检任务适配层。

该模块把 Week 4 合成场景中的起降点和拍照航点转换为有向航段集合。
直线安全时保留直飞航段，直线穿过地形或禁飞区时升至巡航高度，
使用禁飞区角点可见性图生成确定性的高空绕行航迹，再交给统一能耗模型。
"""

from collections.abc import Sequence
from dataclasses import dataclass
from heapq import heappop, heappush
from math import hypot, inf, isfinite

from week03.vrp_ortools.multi_sortie_vrp import VRPResult, solve_multi_sortie_vrp, verify_vrp_solution
from week04.energy_model import EnergyModelConfig, PathEnergy, battery_budget_wh, path_energy
from week04.mountain_pv_scene import MountainPVScene, Point


@dataclass(frozen=True)
class MissionConfig:
    """场景安全检查和能耗计算参数。"""

    energy: EnergyModelConfig = EnergyModelConfig()
    min_terrain_clearance_m: float = 0.0
    obstacle_margin_m: float = 3.0
    nfz_margin_m: float = 3.0
    sample_step_m: float = 2.0
    cruise_extra_m: float = 5.0

    def __post_init__(self):
        for name in (
            "min_terrain_clearance_m", "obstacle_margin_m", "nfz_margin_m",
            "sample_step_m", "cruise_extra_m",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a finite non-negative number")
            if not isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be a finite non-negative number")
        if self.sample_step_m == 0.0:
            raise ValueError("sample_step_m must be greater than zero")


@dataclass(frozen=True)
class EdgeRoute:
    """节点 i 到节点 j 的可执行航迹及其诊断。"""

    start: int
    end: int
    waypoints: tuple[Point, ...]
    energy: PathEnergy | None
    feasible: bool
    direct: bool
    reason: str

    @property
    def cost_wh(self) -> float:
        return inf if self.energy is None else self.energy.total_wh


@dataclass(frozen=True)
class InspectionMission:
    """故障点巡检任务的节点、边和有向瓦时矩阵。"""

    scene: MountainPVScene
    config: MissionConfig
    points: tuple[Point, ...]
    routes: tuple[tuple[EdgeRoute, ...], ...]
    cost_matrix_wh: tuple[tuple[float, ...], ...]

    @property
    def node_count(self) -> int:
        return len(self.points)

    @property
    def sortie_budget_wh(self) -> float:
        return battery_budget_wh(self.config.energy)


def _same_point(a: Point, b: Point) -> bool:
    return a == b


def _dedupe(points: Sequence[Point]) -> tuple[Point, ...]:
    result: list[Point] = []
    for point in points:
        if not result or not _same_point(result[-1], point):
            result.append(point)
    return tuple(result)


def _nfz_visible(scene: MountainPVScene, a: Point, b: Point, config: MissionConfig) -> bool:
    return not any(
        box.intersects(a, b, config.nfz_margin_m, vertical=True)
        for box in scene.nfzs
    )


def _corner_nodes(scene: MountainPVScene, config: MissionConfig) -> tuple[tuple[float, float], ...]:
    epsilon = 0.05
    corners: list[tuple[float, float]] = []
    offset = config.nfz_margin_m + epsilon
    for box in scene.nfzs:
        corners.extend((
            (box.x_min - offset, box.y_min - offset),
            (box.x_min - offset, box.y_max + offset),
            (box.x_max + offset, box.y_min - offset),
            (box.x_max + offset, box.y_max + offset),
        ))
    return tuple(corners)


def _high_altitude_xy_path(
    scene: MountainPVScene,
    start: Point,
    end: Point,
    cruise_z: float,
    config: MissionConfig,
) -> tuple[tuple[float, float], ...] | None:
    """在二维禁飞区可见性图中求确定性最短折线路径。"""
    xy_nodes = [(start[0], start[1]), (end[0], end[1]), *_corner_nodes(scene, config)]
    start_index, end_index = 0, 1
    adjacency: list[list[tuple[int, float]]] = [[] for _ in xy_nodes]
    for i in range(len(xy_nodes)):
        for j in range(i + 1, len(xy_nodes)):
            a = (*xy_nodes[i], cruise_z)
            b = (*xy_nodes[j], cruise_z)
            if not _nfz_visible(scene, a, b, config):
                continue
            weight = hypot(xy_nodes[i][0] - xy_nodes[j][0], xy_nodes[i][1] - xy_nodes[j][1])
            adjacency[i].append((j, weight))
            adjacency[j].append((i, weight))

    distances = [inf] * len(xy_nodes)
    previous: list[int | None] = [None] * len(xy_nodes)
    distances[start_index] = 0.0
    queue: list[tuple[float, int]] = [(0.0, start_index)]
    while queue:
        current_distance, current = heappop(queue)
        if current_distance != distances[current]:
            continue
        if current == end_index:
            break
        for neighbor, weight in adjacency[current]:
            candidate = current_distance + weight
            if candidate < distances[neighbor]:
                distances[neighbor] = candidate
                previous[neighbor] = current
                heappush(queue, (candidate, neighbor))
    if not isfinite(distances[end_index]):
        return None

    indices: list[int] = []
    current: int | None = end_index
    while current is not None:
        indices.append(current)
        current = previous[current]
    indices.reverse()
    return tuple(xy_nodes[index] for index in indices)


def _safe_route(
    scene: MountainPVScene,
    start: Point,
    end: Point,
    config: MissionConfig,
) -> tuple[Point, ...] | None:
    cruise_z = max(start[2], end[2], scene.airspace_top + config.cruise_extra_m)
    start_high = (start[0], start[1], cruise_z)
    end_high = (end[0], end[1], cruise_z)
    if not scene.is_segment_safe(
        start, start_high,
        min_terrain_clearance=config.min_terrain_clearance_m,
        step_m=config.sample_step_m,
        obstacle_margin=config.obstacle_margin_m,
        nfz_margin=config.nfz_margin_m,
    ):
        return None
    if not scene.is_segment_safe(
        end_high, end,
        min_terrain_clearance=config.min_terrain_clearance_m,
        step_m=config.sample_step_m,
        obstacle_margin=config.obstacle_margin_m,
        nfz_margin=config.nfz_margin_m,
    ):
        return None
    xy_path = _high_altitude_xy_path(scene, start, end, cruise_z, config)
    if xy_path is None:
        return None
    intermediate = tuple((x, y, cruise_z) for x, y in xy_path[1:-1])
    points = _dedupe((start, start_high, *intermediate, end_high, end))
    if all(
        scene.is_segment_safe(
            a, b,
            min_terrain_clearance=config.min_terrain_clearance_m,
            step_m=config.sample_step_m,
            obstacle_margin=config.obstacle_margin_m,
            nfz_margin=config.nfz_margin_m,
        )
        for a, b in zip(points, points[1:])
    ):
        return points
    return None


def _plan_edge(
    scene: MountainPVScene,
    start_index: int,
    end_index: int,
    start: Point,
    end: Point,
    config: MissionConfig,
) -> EdgeRoute:
    if start_index == end_index:
        return EdgeRoute(start_index, end_index, (start,), None, True, True, "diagonal")
    safety_kwargs = dict(
        min_terrain_clearance=config.min_terrain_clearance_m,
        step_m=config.sample_step_m,
        obstacle_margin=config.obstacle_margin_m,
        nfz_margin=config.nfz_margin_m,
    )
    if scene.is_segment_safe(start, end, **safety_kwargs):
        points = (start, end)
        return EdgeRoute(
            start_index, end_index, points, path_energy(points, config.energy), True, True, "direct"
        )
    points = _safe_route(scene, start, end, config)
    if points is None:
        return EdgeRoute(
            start_index, end_index, (), None, False, False,
            "direct segment and high-altitude detour are unsafe",
        )
    return EdgeRoute(
        start_index, end_index, points, path_energy(points, config.energy), True, False,
        "high-altitude visibility-graph detour",
    )


def build_inspection_mission(
    scene: MountainPVScene,
    config: MissionConfig | None = None,
    *,
    depot: Point | None = None,
) -> InspectionMission:
    """构造有向航段矩阵。单独计算起降垂线时可传入巡航高度的出发点。"""
    if not isinstance(scene, MountainPVScene):
        raise TypeError(f"scene must be MountainPVScene, got {type(scene).__name__}")
    cfg = MissionConfig() if config is None else config
    points = (scene.depot if depot is None else depot, *(fault.p_inspect for fault in scene.faults))
    rows: list[tuple[EdgeRoute, ...]] = []
    matrix_rows: list[tuple[float, ...]] = []
    for i, start in enumerate(points):
        route_row: list[EdgeRoute] = []
        matrix_row: list[float] = []
        for j, end in enumerate(points):
            route = _plan_edge(scene, i, j, start, end, cfg)
            route_row.append(route)
            matrix_row.append(route.cost_wh)
        rows.append(tuple(route_row))
        matrix_rows.append(tuple(matrix_row))
    return InspectionMission(scene, cfg, points, tuple(rows), tuple(matrix_rows))


def build_energy_matrix(mission: InspectionMission) -> tuple[tuple[float, ...], ...]:
    """返回可直接用于 VRP 的有向瓦时矩阵。"""
    return mission.cost_matrix_wh


def plan_safe_route(
    scene: MountainPVScene,
    start: Point,
    end: Point,
    config: MissionConfig | None = None,
) -> tuple[Point, ...] | None:
    """先尝试直飞，再尝试贴近航带高度绕禁飞区，最后尝试高空转场。"""
    cfg = MissionConfig() if config is None else config

    def clear(a, b):
        return scene.is_segment_safe(a, b, cfg.min_terrain_clearance_m, cfg.sample_step_m,
                                     cfg.obstacle_margin_m, cfg.nfz_margin_m)

    if clear(start, end):
        return (start, end) if start != end else (start,)
    height = max(start[2], end[2])
    xy = _high_altitude_xy_path(scene, start, end, height, cfg)
    if xy is None:
        return None
    if len(xy) > 2:
        corners = tuple((x, y, height) for x, y in xy[1:-1])
        route = (start, *corners, end)
        if all(clear(a, b) for a, b in zip(route, route[1:])):
            return route
    return _safe_route(scene, start, end, cfg)


def verify_mission_edges(mission: InspectionMission) -> tuple[bool, str]:
    """复核所有有限航段的几何安全性和能耗一致性。"""
    for i, row in enumerate(mission.routes):
        for j, route in enumerate(row):
            if i == j:
                continue
            if not route.feasible or route.energy is None:
                return False, f"edge {i}->{j} is infeasible: {route.reason}"
            if not route.waypoints or route.waypoints[0] != mission.points[i] or route.waypoints[-1] != mission.points[j]:
                return False, f"edge {i}->{j} endpoint mismatch"
            for start, end in zip(route.waypoints, route.waypoints[1:]):
                if not mission.scene.is_segment_safe(
                    start,
                    end,
                    min_terrain_clearance=mission.config.min_terrain_clearance_m,
                    step_m=mission.config.sample_step_m,
                    obstacle_margin=mission.config.obstacle_margin_m,
                    nfz_margin=mission.config.nfz_margin_m,
                ):
                    return False, f"edge {i}->{j} contains an unsafe segment"
            if abs(route.energy.total_wh - mission.cost_matrix_wh[i][j]) > 1e-9:
                return False, f"edge {i}->{j} energy mismatch"
    return True, "all mission edges are feasible and safe"


def _solver_matrix(mission: InspectionMission) -> tuple[tuple[float, ...], ...]:
    rows: list[tuple[float, ...]] = []
    for i, row in enumerate(mission.cost_matrix_wh):
        values: list[float] = []
        for j, value in enumerate(row):
            if i == j:
                values.append(0.0)
            elif not isfinite(value):
                raise ValueError(f"mission edge {i}->{j} is infeasible")
            else:
                values.append(value)
        rows.append(tuple(values))
    return tuple(rows)


def solve_sorties(
    mission: InspectionMission,
    *,
    max_vehicles: int | None = None,
    time_limit_s: float = 4.0,
    scale: int = 100,
    fixed_vehicle_cost_wh: float = 0.0,
) -> VRPResult:
    """使用现有 OR-Tools VRP 求解器，在 70% 电池能量预算下切分架次。"""
    valid, reason = verify_mission_edges(mission)
    if not valid:
        raise ValueError(reason)
    if mission.node_count == 1:
        return VRPResult(
            feasible=True,
            reason="",
            depot=0,
            max_sortie_cost=mission.sortie_budget_wh,
            sorties=(),
            total_cost=0.0,
            elapsed_ms=0.0,
        )
    matrix = _solver_matrix(mission)
    return solve_multi_sortie_vrp(
        matrix,
        depot=0,
        max_sortie_cost=mission.sortie_budget_wh,
        max_vehicles=max_vehicles,
        scale=scale,
        time_limit_s=time_limit_s,
        fixed_vehicle_cost=fixed_vehicle_cost_wh,
    )


def verify_sortie_result(
    mission: InspectionMission,
    result: VRPResult,
) -> tuple[bool, str]:
    """复核 VRP 架次的闭合性、全点覆盖和边安全性。"""
    if mission.node_count == 1:
        return (True, "all sorties are closed, covered, energy-bounded, and safe")
    matrix = _solver_matrix(mission)
    ok, reason = verify_vrp_solution(
        result,
        matrix,
        depot=0,
        max_sortie_cost=mission.sortie_budget_wh,
    )
    if not ok:
        return False, reason
    seen: list[int] = []
    for sortie in result.sorties:
        for start, end in zip(sortie.nodes, sortie.nodes[1:]):
            if not mission.routes[start][end].feasible:
                return False, f"sortie {sortie.sortie_id} uses unsafe edge {start}->{end}"
        seen.extend(node for node in sortie.nodes[1:-1] if node != 0)
    expected = list(range(1, mission.node_count))
    if sorted(seen) != expected:
        return False, "sorties do not visit every inspection point exactly once"
    return True, "all sorties are closed, covered, energy-bounded, and safe"

