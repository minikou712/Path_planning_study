"""第 1–2 周路径规划与轨迹平滑算法的统一复用入口（零第三方依赖）。

示例::

    from planners import plan_2d, plan_3d, smooth_path
    from week02.benchmark_map import BENCHMARK_GRID, START, GOAL

    res = plan_2d(BENCHMARK_GRID, START, GOAL, method="astar")
    smooth = smooth_path(res.path, grid=BENCHMARK_GRID, method="safe_bspline", safety_margin=0.25)
"""

from week02.smoothing.smooth_path import ClearanceReport

from planners.grid2d import (
    METHODS_2D,
    astar_2d,
    dijkstra_2d,
    plan_2d,
    point_clearance_2d,
    rrt_star_2d,
    segment_clearance_2d,
    segment_is_free_2d,
    theta_star_2d,
)
from planners.grid3d import (
    METHODS_3D,
    astar_3d,
    plan_3d,
    point_is_free_3d,
    rrt_star_3d,
    segment_is_free_3d,
    theta_star_3d,
)
from planners.mission import (
    BoustrophedonCell,
    CPPPlan,
    CPPSortie,
    HeadingSweepResult,
    SortieSplitResult,
    TSPResult,
    VRPResult,
    VRPSortie,
    build_euclidean_matrix,
    compute_swath_spacing,
    optimize_cpp_heading,
    plan_cpp_2d,
    resolve_swath_params,
    solve_tsp_ga,
    solve_tsp_nn_2opt,
    solve_vrp_ortools,
    split_cpp_into_sorties,
    two_opt_improve,
    verify_vrp_solution,
)
from planners.smoothing import (
    SMOOTH_METHODS,
    check_clearance_2d,
    simplify_path,
    smooth_path,
)
from planners.types import PlanResult, SmoothResult


__all__ = [
    "BoustrophedonCell",
    "CPPPlan",
    "CPPSortie",
    "ClearanceReport",
    "HeadingSweepResult",
    "METHODS_2D",
    "METHODS_3D",
    "PlanResult",
    "SMOOTH_METHODS",
    "SmoothResult",
    "SortieSplitResult",
    "TSPResult",
    "VRPResult",
    "VRPSortie",
    "astar_2d",
    "astar_3d",
    "build_euclidean_matrix",
    "check_clearance_2d",
    "compute_swath_spacing",
    "dijkstra_2d",
    "optimize_cpp_heading",
    "plan_2d",
    "plan_3d",
    "plan_cpp_2d",
    "point_clearance_2d",
    "point_is_free_3d",
    "resolve_swath_params",
    "rrt_star_2d",
    "rrt_star_3d",
    "segment_clearance_2d",
    "segment_is_free_2d",
    "segment_is_free_3d",
    "simplify_path",
    "smooth_path",
    "solve_tsp_ga",
    "solve_tsp_nn_2opt",
    "solve_vrp_ortools",
    "split_cpp_into_sorties",
    "theta_star_2d",
    "theta_star_3d",
    "two_opt_improve",
    "verify_vrp_solution",
]
