"""二维路径规划与净空检测统一函数接口（封装 week01 与 week02）。

坐标约定：``(row, col)`` 表示格子中心，``grid[row][col] == '#'`` 为障碍。
"""

from collections.abc import Sequence
import time
from typing import Any

from week01.astar.animate_astar import search as _astar_search
from week01.dijkstra.animate_dijkstra import search as _dijkstra_search
from week01.theta_star.animate_theta_star import search as _theta_star_search
from week02.benchmark_map import (
    path_length as _path_length_2d,
    point_clearance as _point_clearance_2d,
    segment_clearance as _segment_clearance_2d,
    segment_is_free as _segment_is_free_2d,
)
from week02.rrt_star.animate_rrt_star import search as _rrt_star_search

from planners.types import (
    Grid2D,
    PlanResult,
    as_float_point_2d,
    as_grid_coord_2d,
    normalize_grid_2d,
    validate_non_negative,
    validate_resolution,
)


METHODS_2D: tuple[str, ...] = ("dijkstra", "astar", "theta_star", "rrt_star")


def _cell_is_free_2d(grid: Grid2D, cell: tuple[int, int]) -> bool:
    r, c = cell
    return 0 <= r < len(grid) and 0 <= c < len(grid[0]) and grid[r][c] != "#"


def _run_graph_2d(
    method: str,
    search_fn: Any,
    grid: Sequence[str],
    start: Sequence[int],
    goal: Sequence[int],
    *,
    resolution_m: float = 1.0,
) -> PlanResult:
    norm_grid = normalize_grid_2d(grid)
    res_m = validate_resolution(resolution_m)
    start_rc = as_grid_coord_2d(start, "start")
    goal_rc = as_grid_coord_2d(goal, "goal")

    if not _cell_is_free_2d(norm_grid, start_rc) or not _cell_is_free_2d(norm_grid, goal_rc):
        return PlanResult(
            method=method,
            dimension=2,
            path=None,
            length_m=None,
            climb_m=None,
            elapsed_ms=0.0,
            expanded_count=0,
            resolution_m=res_m,
            raw=None,
        )

    t0 = time.perf_counter()
    raw_path, expanded = search_fn(norm_grid, start_rc, goal_rc)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    if raw_path is None:
        return PlanResult(
            method=method,
            dimension=2,
            path=None,
            length_m=None,
            climb_m=None,
            elapsed_ms=elapsed_ms,
            expanded_count=len(expanded),
            resolution_m=res_m,
            raw=expanded,
        )

    path_tuple = tuple((float(r), float(c)) for r, c in raw_path)
    return PlanResult(
        method=method,
        dimension=2,
        path=path_tuple,
        length_m=_path_length_2d(path_tuple, resolution=res_m),
        climb_m=0.0,
        elapsed_ms=elapsed_ms,
        expanded_count=len(expanded),
        resolution_m=res_m,
        raw=expanded,
    )


def dijkstra_2d(
    grid: Sequence[str],
    start: Sequence[int],
    goal: Sequence[int],
    *,
    resolution_m: float = 1.0,
) -> PlanResult:
    """运行二维四邻接 Dijkstra 最短路规划。"""
    return _run_graph_2d("dijkstra", _dijkstra_search, grid, start, goal, resolution_m=resolution_m)


def astar_2d(
    grid: Sequence[str],
    start: Sequence[int],
    goal: Sequence[int],
    *,
    resolution_m: float = 1.0,
) -> PlanResult:
    """运行二维四邻接 A* 启发式规划。"""
    return _run_graph_2d("astar", _astar_search, grid, start, goal, resolution_m=resolution_m)


def theta_star_2d(
    grid: Sequence[str],
    start: Sequence[int],
    goal: Sequence[int],
    *,
    resolution_m: float = 1.0,
) -> PlanResult:
    """运行二维 Basic Theta* 任意角度路径规划。"""
    return _run_graph_2d("theta_star", _theta_star_search, grid, start, goal, resolution_m=resolution_m)


def rrt_star_2d(
    grid: Sequence[str],
    start: Sequence[int | float],
    goal: Sequence[int | float],
    *,
    max_iter: int = 1500,
    step_size: float = 1.8,
    goal_sample_rate: float = 0.10,
    goal_tolerance: float = 1.8,
    rewire_radius: float = 3.5,
    clearance_margin: float = 0.0,
    seed: int = 42,
    record_history: bool = False,
    resolution_m: float = 1.0,
) -> PlanResult:
    """运行二维连续空间 RRT* 路径规划（clearance_margin 单位为米，其余几何参数为格数）。"""
    norm_grid = normalize_grid_2d(grid)
    res_m = validate_resolution(resolution_m)
    margin_m = validate_non_negative(clearance_margin, "clearance_margin")
    start_pt = as_float_point_2d(start, "start")
    goal_pt = as_float_point_2d(goal, "goal")
    margin_cells = margin_m / res_m

    t0 = time.perf_counter()
    raw_res = _rrt_star_search(
        norm_grid,
        start_pt,
        goal_pt,
        max_iter=max_iter,
        step_size=step_size,
        goal_sample_rate=goal_sample_rate,
        goal_tolerance=goal_tolerance,
        rewire_radius=rewire_radius,
        clearance_margin=margin_cells,
        seed=seed,
        record_history=record_history,
    )
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    if raw_res.path is None:
        return PlanResult(
            method="rrt_star",
            dimension=2,
            path=None,
            length_m=None,
            climb_m=None,
            elapsed_ms=elapsed_ms,
            expanded_count=raw_res.iterations_run,
            resolution_m=res_m,
            raw=raw_res,
        )

    path_tuple = tuple((float(r), float(c)) for r, c in raw_res.path)
    return PlanResult(
        method="rrt_star",
        dimension=2,
        path=path_tuple,
        length_m=_path_length_2d(path_tuple, resolution=res_m),
        climb_m=0.0,
        elapsed_ms=elapsed_ms,
        expanded_count=raw_res.iterations_run,
        resolution_m=res_m,
        raw=raw_res,
    )


def plan_2d(
    grid: Sequence[str],
    start: Sequence[int | float],
    goal: Sequence[int | float],
    *,
    method: str = "astar",
    resolution_m: float = 1.0,
    **kwargs: Any,
) -> PlanResult:
    """按名称统一分发调用二维路径规划算法（dijkstra / astar / theta_star / rrt_star）。"""
    key = method.strip().lower()
    dispatch = {
        "dijkstra": dijkstra_2d,
        "astar": astar_2d,
        "theta_star": theta_star_2d,
        "rrt_star": rrt_star_2d,
    }
    fn = dispatch.get(key)
    if fn is None:
        raise ValueError(f"Unknown 2D planner method {method!r}; choose from {METHODS_2D}")
    return fn(grid, start, goal, resolution_m=resolution_m, **kwargs)


def point_clearance_2d(
    point: Sequence[int | float],
    grid: Sequence[str],
    *,
    resolution_m: float = 1.0,
) -> float:
    """计算二维点到最近障碍物的精确有符号欧氏净空（米）。"""
    norm_grid = normalize_grid_2d(grid)
    res_m = validate_resolution(resolution_m)
    return _point_clearance_2d(as_float_point_2d(point, "point"), norm_grid, resolution=res_m)


def segment_clearance_2d(
    a: Sequence[int | float],
    b: Sequence[int | float],
    grid: Sequence[str],
    *,
    resolution_m: float = 1.0,
) -> float:
    """计算二维线段 a->b 到所有障碍物的精确最小净空（米）。"""
    norm_grid = normalize_grid_2d(grid)
    res_m = validate_resolution(resolution_m)
    return _segment_clearance_2d(
        as_float_point_2d(a, "a"),
        as_float_point_2d(b, "b"),
        norm_grid,
        resolution=res_m,
    )


def segment_is_free_2d(
    a: Sequence[int | float],
    b: Sequence[int | float],
    grid: Sequence[str],
    *,
    clearance_margin: float = 0.0,
    resolution_m: float = 1.0,
) -> bool:
    """判定二维线段全程净空是否严格大于安全裕度（米）。"""
    norm_grid = normalize_grid_2d(grid)
    res_m = validate_resolution(resolution_m)
    margin_m = validate_non_negative(clearance_margin, "clearance_margin")
    return _segment_is_free_2d(
        as_float_point_2d(a, "a"),
        as_float_point_2d(b, "b"),
        norm_grid,
        clearance_margin=margin_m,
        resolution=res_m,
    )
