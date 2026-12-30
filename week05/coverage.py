"""山地光伏 CPP 对照。仅扫描段开相机，整条闭合路径计费，单位 m、s、Wh。"""

from bisect import bisect_left, bisect_right
from dataclasses import dataclass, replace
from math import ceil, dist, isfinite, radians, tan
from random import Random

from week03.cpp.pv_cpp import compute_swath_spacing, generate_cpp_path
from week04.energy_model import EnergyModelConfig, PathEnergy, path_energy
from week04.mission import MissionConfig, plan_safe_route
from week04.mountain_pv_scene import MountainPVScene, Point
from week05.contours import contour_polylines

Path3D = tuple[Point, ...]


@dataclass(frozen=True)
class CoverageConfig:
    """仿真相机固定朝向，横幅沿北向，纵幅沿东向。"""

    altitude_m: float = 30.0
    hfov_deg: float = 60.0
    vfov_deg: float = 45.0
    side_overlap: float = 0.20
    contour_level_spacing_m: float = 1.0
    altitude_quantum_m: float = 5.0
    path_sample_step_m: float = 4.0
    coverage_grid_step_m: float = 1.0
    route_clearance_m: float = 8.0
    target_coverage: float = 0.97
    energy: EnergyModelConfig = EnergyModelConfig()

    def __post_init__(self):
        compute_swath_spacing(self.altitude_m, self.hfov_deg, self.side_overlap)
        for name in ('vfov_deg', 'contour_level_spacing_m', 'altitude_quantum_m',
                     'path_sample_step_m', 'coverage_grid_step_m', 'target_coverage'):
            value = getattr(self, name)
            if type(value) not in (float, int) or not isfinite(value) or value <= 0:
                raise ValueError(f'{name} 必须为正且有限')
        if self.vfov_deg >= 180 or self.target_coverage > 1:
            raise ValueError('垂直视场角须小于 180°，覆盖率上限为 1')
        if type(self.route_clearance_m) not in (float, int) or not 0 <= self.route_clearance_m <= self.altitude_m:
            raise ValueError('巡航净空应在零和目标离地高度之间')

    @property
    def footprint_width_m(self) -> float:
        return 2.0 * self.altitude_m * tan(radians(self.hfov_deg / 2.0))

    @property
    def footprint_height_m(self) -> float:
        return 2.0 * self.altitude_m * tan(radians(self.vfov_deg / 2.0))

    @property
    def swath_spacing_m(self) -> float:
        _, spacing = compute_swath_spacing(
            self.altitude_m, self.hfov_deg, self.side_overlap
        )
        return spacing

    @property
    def mission_config(self) -> MissionConfig:
        return MissionConfig(energy=self.energy, min_terrain_clearance_m=self.route_clearance_m,
                             sample_step_m=min(1.0, self.path_sample_step_m), cruise_extra_m=0.0)


@dataclass(frozen=True)
class CoverageResult:
    method: str
    routing: str
    waypoints: Path3D
    sweeps: tuple[Path3D, ...]
    transfers: tuple[Path3D, ...]
    sweep_length_m: float
    transition_length_m: float
    total_length_m: float
    total_climb_m: float
    total_descent_m: float
    turn_count: int
    covered_cells: int
    target_cells: int
    safe: bool
    energy: PathEnergy

    @property
    def coverage_ratio(self):
        return self.covered_cells / self.target_cells

    @property
    def primitive_count(self):
        return len(self.sweeps)

    @property
    def energy_wh(self) -> float:
        return self.energy.total_wh

    @property
    def sweep_climb_m(self) -> float:
        return sum(max(0.0, b[2] - a[2]) for line in self.sweeps for a, b in zip(line, line[1:]))

    def to_dict(self) -> dict:
        return {
            "method": self.method,
            "routing": self.routing,
            "primitive_count": self.primitive_count,
            "sweep_length_m": self.sweep_length_m,
            "transition_length_m": self.transition_length_m,
            "total_length_m": self.total_length_m,
            "total_climb_m": self.total_climb_m,
            "sweep_climb_m": self.sweep_climb_m,
            "transition_climb_m": self.total_climb_m - self.sweep_climb_m,
            "total_descent_m": self.total_descent_m,
            "turn_count": self.turn_count,
            "duration_s": self.energy.duration_s,
            "coverage_ratio": self.coverage_ratio,
            "covered_cells": self.covered_cells,
            "target_cells": self.target_cells,
            "safe": self.safe,
            "energy_wh": self.energy.total_wh,
            "energy_components_wh": {
                "hover": self.energy.hover_wh,
                "horizontal_drag": self.energy.horizontal_drag_wh,
                "vertical": self.energy.vertical_wh,
                "acceleration": self.energy.acceleration_wh,
                "power_floor_clamp": self.energy.clamp_wh,
                "turn": self.energy.turn_wh,
            },
        }


class CoverageGrid:
    """等面积格心判定。目标掩膜与两种方法的航线无关。"""

    def __init__(self, scene: MountainPVScene, cfg: CoverageConfig):
        self.scene = scene
        self.cfg = cfg
        width, height = scene.config.width, scene.config.height
        nx = ceil(width / cfg.coverage_grid_step_m)
        ny = ceil(height / cfg.coverage_grid_step_m)
        self.cell_area_m2 = width * height / (nx * ny)
        self.xs = [(i + 0.5) * width / nx for i in range(nx)]
        self.ys = [(j + 0.5) * height / ny for j in range(ny)]
        self.target = set(range(nx * ny))
        safety = cfg.mission_config
        for box in scene.nfzs + scene.obstacles:
            margin = safety.nfz_margin_m if box in scene.nfzs else safety.obstacle_margin_m
            self.target.difference_update(self._rectangle(box.x_min - margin, box.x_max + margin,
                                                          box.y_min - margin, box.y_max + margin))
        if not self.target:
            raise ValueError('场内没有有效覆盖网格，请检查场区或网格步长')

    def _rectangle(self, xmin, xmax, ymin, ymax):
        start, stop = bisect_left(self.xs, xmin), bisect_right(self.xs, xmax)
        for row in range(bisect_left(self.ys, ymin), bisect_right(self.ys, ymax)):
            offset = row * len(self.xs)
            yield from range(offset + start, offset + stop)

    def center(self, index):
        row, col = divmod(index, len(self.xs))
        return self.xs[col], self.ys[row]

    def footprint(self, point: Point) -> set[int]:
        """下视矩形足迹随实际离地高度缩放。仅返回目标区域内的格心编号。"""
        x, y, _ = point
        ratio = self.scene.terrain_clearance(point) / self.cfg.altitude_m
        dx = ratio * self.cfg.footprint_height_m / 2
        dy = ratio * self.cfg.footprint_width_m / 2
        return self.target.intersection(self._rectangle(x - dx, x + dx, y - dy, y + dy))

    def covered(self, sweeps):
        covered = set()
        for sweep in sweeps:
            for point in sweep:
                covered.update(self.footprint(point))
        return covered


def _sample_line(a, b, step):
    count = max(1, ceil(dist(a, b) / step))
    for i in range(count):
        yield (a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count)


def _zigzag_sweeps(scene, cfg):
    """第 3 周多边形扫描带按东西向布设，沿带重新查询连续地形。"""
    width, height = scene.config.width, scene.config.height
    outer = ((0, 0), (width, 0), (width, height), (0, height))
    holes = tuple(((b.x_min, b.y_min), (b.x_max, b.y_min),
                   (b.x_max, b.y_max), (b.x_min, b.y_max)) for b in scene.nfzs + scene.obstacles)
    # 闭盒边界也视为碰撞，扫描端点再退 5 cm。
    plan = generate_cpp_path(outer, holes, heading_deg=0, buffer_m=cfg.mission_config.nfz_margin_m + 0.05,
                             swath_spacing=cfg.swath_spacing_m, footprint_m=cfg.footprint_width_m)
    for start, end in plan.sweep_segments:
        xy = (*_sample_line(start, end, cfg.path_sample_step_m), end)
        yield tuple((x, y, scene.eval_terrain_z(x, y) + cfg.altitude_m) for x, y in xy)


def _safe(scene, start, end, safety):
    return scene.is_segment_safe(start, end, safety.min_terrain_clearance_m, safety.sample_step_m,
                                 safety.obstacle_margin_m, safety.nfz_margin_m)


def _safe_contours(scene, cfg):
    """每条等高线使用一个量化海拔。以真实场景裁掉不安全的子段。"""
    safety = cfg.mission_config
    for level, line in contour_polylines(scene, cfg.contour_level_spacing_m):
        z = cfg.altitude_m + cfg.altitude_quantum_m * round(level / cfg.altitude_quantum_m)
        xy = [p for a, b in zip(line, line[1:]) for p in _sample_line(a, b, cfg.path_sample_step_m)]
        xy.append(line[-1])
        chunk = []
        for x, y in xy:
            point = (x, y, z)
            if chunk and not _safe(scene, chunk[-1], point, safety):
                if len(chunk) >= 2:
                    yield tuple(chunk)
                chunk = []
            chunk.append(point)
        if len(chunk) >= 2:
            yield tuple(chunk)


def _grow_primitives(grid: CoverageGrid) -> list[Path3D]:
    """从未覆盖格心选种，沿最近候选等高线双向生长，重复部分提前终止。"""
    scene, cfg = grid.scene, grid.cfg
    lines = list(_safe_contours(scene, cfg))
    rng = Random(scene.config.seed)
    uncovered = grid.target.copy()
    primitives = []
    failed = 0
    candidates = [(point[:2], i, j) for i, line in enumerate(lines) for j, point in enumerate(line)]
    while candidates and len(uncovered) > len(grid.target) * (1 - cfg.target_coverage) and failed < 50:
        seed = grid.center(rng.choice(sorted(uncovered)))
        xy, i, j = min(candidates, key=lambda item: dist(item[0], seed))
        line = lines[i]
        if dist(xy, seed) > cfg.footprint_width_m or not grid.footprint(line[j]) & uncovered:
            failed += 1
            continue
        length = 0.0
        ends = []
        for direction in (-1, 1):
            k = j
            while 0 <= k + direction < len(line):
                point = line[k + direction]
                step = dist(line[k], point)
                footprint = grid.footprint(point)
                if not footprint or length + step > 800 or len(footprint & uncovered) < 0.20 * len(footprint):
                    break
                length += step
                k += direction
            ends.append(k)
        first, last = ends
        if first == last:
            failed += 1
            continue
        primitive = line[first:last + 1]
        primitives.append(primitive)
        uncovered.difference_update(grid.covered([primitive]))
        failed = 0
    return primitives


def _order_contours(primitives, launch, scene, cfg, *, greedy=False):
    """以每条基元的两个飞行方向为候选，优化含起降点的有向转场能耗。"""
    safety = cfg.mission_config
    paths = [(launch,)]
    for line in primitives:
        paths.extend((line, line[::-1]))

    def cost(i, j):
        route = plan_safe_route(scene, paths[i][-1], paths[j][0], safety)
        if not route:
            raise ValueError(f'等高线转场无法连通 {paths[i][-1]} → {paths[j][0]}')
        return path_energy(route, cfg.energy, continuous=True).total_wh

    try:
        from ortools.constraint_solver import pywrapcp, routing_enums_pb2
    except ImportError:
        pywrapcp = None
    if greedy or pywrapcp is None:
        order = [0]
        remaining = list(range(1, len(paths)))
        while remaining:
            choice = min(remaining, key=lambda j: cost(order[-1], j))
            order.append(choice)
            remaining.remove(choice)
            remaining.remove(choice + 1 if choice % 2 else choice - 1)
        if greedy:
            return tuple(paths[i] for i in order[1:]), 'greedy energy'
        from week03.tsp_ga.ga_tsp import two_opt_improve

        matrix = [[cost(i, j) if i != j else 0.0 for j in order] for i in order]
        tour = two_opt_improve([*range(len(order)), 0], matrix)
        return tuple(paths[order[i]] for i in tour[1:-1]), 'greedy + directed 2-opt'

    # 每个方向使用独立节点。负罚值的 disjunction 强制二选一。
    manager = pywrapcp.RoutingIndexManager(len(paths), 1, 0)
    routing = pywrapcp.RoutingModel(manager)
    for i in range(1, len(paths), 2):
        routing.AddDisjunction([manager.NodeToIndex(i), manager.NodeToIndex(i + 1)], -1, 1)
    # 回调前完成路线和能耗计算，避免 Python 异常被求解器回调吞掉。
    matrix = [[round(cost(i, j) * 1_000_000) if i != j else 0
               for j in range(len(paths))] for i in range(len(paths))]

    def arc_cost(i, j):
        return matrix[manager.IndexToNode(i)][manager.IndexToNode(j)]

    routing.SetArcCostEvaluatorOfAllVehicles(routing.RegisterTransitCallback(arc_cost))
    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GREEDY_DESCENT
    solution = routing.SolveWithParameters(params)
    if solution is None:
        raise ValueError('等高线有向转场求解失败')
    index = routing.Start(0)
    order = []
    while not routing.IsEnd(index):
        index = solution.Value(routing.NextVar(index))
        if not routing.IsEnd(index):
            order.append(manager.IndexToNode(index))
    if sorted((i - 1) // 2 for i in order) != list(range(len(primitives))):
        raise RuntimeError('有向转场解中的基元有遗漏或重复')
    return tuple(paths[i] for i in order), 'OR-Tools ATSP'


def _evaluate(grid: CoverageGrid, method: str, sweeps: tuple[Path3D, ...], routing: str):
    scene, cfg = grid.scene, grid.cfg
    safety = cfg.mission_config
    launch = _launch_point(scene, cfg)
    current = launch
    points = [scene.depot, launch]
    transfers = [(scene.depot, launch)]
    if not sweeps:
        raise ValueError(f'{method} 未生成有效扫描段，请检查地形、等高距和净空')
    for sweep in (*sweeps, (launch,)):
        route = plan_safe_route(scene, current, sweep[0], safety)
        if not route:
            raise ValueError(f'{method} 无法安全转场 {current} → {sweep[0]}')
        transfers.append(route)
        points.extend(route[1:])
        points.extend(sweep[1:])
        current = sweep[-1]
    transfers.append((launch, scene.depot))
    points.append(scene.depot)
    # 起降点在地面上方 0.5 m。仅起降垂线允许低于巡航净空。
    if not scene.is_segment_safe(scene.depot, launch, obstacle_margin=safety.obstacle_margin_m,
                                 nfz_margin=safety.nfz_margin_m):
        raise ValueError('起降垂线被阻挡')
    for start, end in zip(points[1:-1], points[2:-1]):
        if not _safe(scene, start, end, safety):
            raise ValueError(f'{method} 航段未通过净空检查 {start} → {end}')
    energy = path_energy(points, cfg.energy, continuous=True)
    sweep_length = sum(dist(a, b) for line in sweeps for a, b in zip(line, line[1:]))
    transfer_length = sum(dist(a, b) for line in transfers for a, b in zip(line, line[1:]))
    return CoverageResult(
        method=method, routing=routing, waypoints=tuple(points), sweeps=sweeps, transfers=tuple(transfers),
        sweep_length_m=sweep_length, transition_length_m=transfer_length, total_length_m=energy.distance_m,
        total_climb_m=sum(segment.climb_m for segment in energy.segments),
        total_descent_m=sum(segment.descent_m for segment in energy.segments),
        turn_count=energy.turn_count, covered_cells=len(grid.covered(sweeps)), target_cells=len(grid.target),
        safe=True, energy=energy,
    )


def _launch_point(scene, cfg):
    x, y, _ = scene.depot
    return x, y, scene.eval_terrain_z(x, y) + cfg.altitude_m


def build_zigzag_coverage(scene: MountainPVScene, config: CoverageConfig | None = None) -> CoverageResult:
    cfg = config or CoverageConfig()
    grid = CoverageGrid(scene, cfg)
    return _evaluate(grid, 'cross_slope_zigzag', tuple(_zigzag_sweeps(scene, cfg)), 'Boustrophedon')


def build_capg_coverage(scene: MountainPVScene, config: CoverageConfig | None = None, *,
                        quantize=True, greedy=False, price_turns=True) -> CoverageResult:
    """消融时固定水平基元。排序权重仅用于选路，返回值始终按配置的完整模型核算。"""
    cfg = config or CoverageConfig()
    grid = CoverageGrid(scene, cfg)
    primitives = _grow_primitives(grid)
    if not primitives:
        raise ValueError('未找到可用等高线，请检查高程范围与等高距')
    if not quantize:
        # 恢复沿线真实地形的细微起伏，保留选种与生长结果，重新验收覆盖率和净空。
        primitives = [tuple((x, y, scene.eval_terrain_z(x, y) + cfg.altitude_m) for x, y, _ in line)
                      for line in primitives]
    ordering = cfg if price_turns else replace(cfg, energy=replace(cfg.energy, turn_power_w=0.0))
    sweeps, routing = _order_contours(primitives, _launch_point(scene, cfg), scene, ordering, greedy=greedy)
    return _evaluate(grid, 'capg_contour', sweeps, routing)


def compare_coverage(scene: MountainPVScene, config: CoverageConfig | None = None) -> tuple[CoverageResult, CoverageResult]:
    cfg = config or CoverageConfig()
    return build_capg_coverage(scene, cfg), build_zigzag_coverage(scene, cfg)

