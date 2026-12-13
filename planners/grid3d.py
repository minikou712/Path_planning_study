"""三维路径规划与精确体素碰撞检测统一函数接口（封装 week01 与 week02）。

坐标约定：``(x, y, z)`` 表示体素中心，地图按 ``grid[z][y][x]`` 索引，``'#'`` 为障碍。
"""

from collections.abc import Sequence
import time
from typing import Any

from week01.astar3d.animate_astar3d import search as _astar3d_search
from week01.theta_star3d.animate_theta_star3d import search as _theta_star3d_search
from week02.benchmark3d.rrt_star3d import search as _rrt_star3d_search
from week02.benchmark3d.scene3d import (
    path_length_3d as _path_length_3d,
    point_is_free_3d as _point_is_free_3d,
    segment_is_free_3d as _segment_is_free_3d,
    total_climb_3d as _total_climb_3d,
)

from planners.types import (
    Grid3D,
    PlanResult,
    as_float_point_3d,
    as_grid_coord_3d,
    normalize_grid_3d,
    validate_resolution,
)


METHODS_3D: tuple[str, ...] = ("astar", "theta_star", "rrt_star")


def _voxel_is_free_3d(grid: Grid3D, point: tuple[int, int, int]) -> bool:
    x, y, z = point
    return (
        0 <= z < len(grid)
        and 0 <= y < len(grid[0])
        and 0 <= x < len(grid[0][0])
        and grid[z][y][x] != "#"
    )


def _run_graph_3d(
    method: str,
    search_fn: Any,
    grid: Sequence[Sequence[str]],
    start: Sequence[int],
    goal: Sequence[int],
    *,
    resolution_m: float = 1.0,
) -> PlanResult:
    norm_grid = normalize_grid_3d(grid)
    res_m = validate_resolution(resolution_m)
    start_xyz = as_grid_coord_3d(start, "start")
    goal_xyz = as_grid_coord_3d(goal, "goal")

    if not _voxel_is_free_3d(norm_grid, start_xyz) or not _voxel_is_free_3d(norm_grid, goal_xyz):
        return PlanResult(
            method=method,
            dimension=3,
            path=None,
            length_m=None,
            climb_m=None,
            elapsed_ms=0.0,
            expanded_count=0,
            resolution_m=res_m,
            raw=None,
        )

    t0 = time.perf_counter()
    raw_path, expanded = search_fn(norm_grid, start_xyz, goal_xyz)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    if raw_path is None:
        return PlanResult(
            method=method,
            dimension=3,
            path=None,
            length_m=None,
            climb_m=None,
            elapsed_ms=elapsed_ms,
            expanded_count=len(expanded),
            resolution_m=res_m,
            raw=expanded,
        )

    path_tuple = tuple((float(x), float(y), float(z)) for x, y, z in raw_path)
    return PlanResult(
        method=method,
        dimension=3,
        path=path_tuple,
        length_m=_path_length_3d(path_tuple, resolution=res_m),
        climb_m=_total_climb_3d(path_tuple, resolution=res_m),
        elapsed_ms=elapsed_ms,
        expanded_count=len(expanded),
        resolution_m=res_m,
        raw=expanded,
    )


def astar_3d(
    grid: Sequence[Sequence[str]],
    start: Sequence[int],
    goal: Sequence[int],
    *,
    resolution_m: float = 1.0,
) -> PlanResult:
    """运行三维六邻接 A* 路径规划。"""
    return _run_graph_3d("astar", _astar3d_search, grid, start, goal, resolution_m=resolution_m)


def theta_star_3d(
    grid: Sequence[Sequence[str]],
    start: Sequence[int],
    goal: Sequence[int],
    *,
    resolution_m: float = 1.0,
) -> PlanResult:
    """运行三维 Basic Theta* 任意角度路径规划。"""
    return _run_graph_3d("theta_star", _theta_star3d_search, grid, start, goal, resolution_m=resolution_m)


def rrt_star_3d(
    grid: Sequence[Sequence[str]],
    start: Sequence[int | float],
    goal: Sequence[int | float],
    *,
    max_iter: int = 1600,
    step_size: float = 1.6,
    goal_sample_rate: float = 0.12,
    goal_tolerance: float = 1.8,
    rewire_radius: float = 3.2,
    seed: int = 42,
    record_history: bool = False,
    resolution_m: float = 1.0,
) -> PlanResult:
    """运行三维连续空间 RRT* 路径规划。"""
    norm_grid = normalize_grid_3d(grid)
    res_m = validate_resolution(resolution_m)
    start_pt = as_float_point_3d(start, "start")
    goal_pt = as_float_point_3d(goal, "goal")

    t0 = time.perf_counter()
    raw_res = _rrt_star3d_search(
        norm_grid,
        start_pt,
        goal_pt,
        max_iter=max_iter,
        step_size=step_size,
        goal_sample_rate=goal_sample_rate,
        goal_tolerance=goal_tolerance,
        rewire_radius=rewire_radius,
        seed=seed,
        record_history=record_history,
    )
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    if raw_res.path is None:
        return PlanResult(
            method="rrt_star",
            dimension=3,
            path=None,
            length_m=None,
            climb_m=None,
            elapsed_ms=elapsed_ms,
            expanded_count=raw_res.iterations_run,
            resolution_m=res_m,
            raw=raw_res,
        )

    path_tuple = tuple((float(x), float(y), float(z)) for x, y, z in raw_res.path)
    return PlanResult(
        method="rrt_star",
        dimension=3,
        path=path_tuple,
        length_m=_path_length_3d(path_tuple, resolution=res_m),
        climb_m=_total_climb_3d(path_tuple, resolution=res_m),
        elapsed_ms=elapsed_ms,
        expanded_count=raw_res.iterations_run,
        resolution_m=res_m,
        raw=raw_res,
    )


def plan_3d(
    grid: Sequence[Sequence[str]],
    start: Sequence[int | float],
    goal: Sequence[int | float],
    *,
    method: str = "theta_star",
    resolution_m: float = 1.0,
    **kwargs: Any,
) -> PlanResult:
    """按名称统一分发调用三维路径规划算法（astar / theta_star / rrt_star）。"""
    key = method.strip().lower()
    dispatch = {
        "astar": astar_3d,
        "theta_star": theta_star_3d,
        "rrt_star": rrt_star_3d,
    }
    fn = dispatch.get(key)
    if fn is None:
        raise ValueError(f"Unknown 3D planner method {method!r}; choose from {METHODS_3D}")
    return fn(grid, start, goal, resolution_m=resolution_m, **kwargs)


def point_is_free_3d(point: Sequence[int | float], grid: Sequence[Sequence[str]]) -> bool:
    """判断三维连续点是否在地图内且未落入任何障碍体素。"""
    return _point_is_free_3d(as_float_point_3d(point, "point"), normalize_grid_3d(grid))


def segment_is_free_3d(
    a: Sequence[int | float], b: Sequence[int | float], grid: Sequence[Sequence[str]]
) -> bool:
    """判断三维线段 a->b 是否无越界且未触及任何障碍体素（含面、棱、角）。"""
    return _segment_is_free_3d(
        as_float_point_3d(a, "a"),
        as_float_point_3d(b, "b"),
        normalize_grid_3d(grid),
    )
