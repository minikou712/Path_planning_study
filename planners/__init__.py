"""第 1–5 周路径规划、轨迹平滑、任务调度和山地覆盖的统一复用入口。

OR-Tools 仅在求解时导入，等高线排序在标准库环境下使用有向 2-opt。

示例::

    from planners import plan_2d, plan_3d, smooth_path, plan_cpp_2d, solve_tsp_ga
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
    build_slope_energy_matrix,
    compute_gap_percent,
    compute_swath_spacing,
    optimize_cpp_heading,
    plan_cpp_2d,
    resolve_swath_params,
    solve_tsp_ga,
    solve_tsp_multistart_2opt,
    solve_tsp_nn_2opt,
    solve_vrp_ortools,
    split_cpp_into_sorties,
    tour_fitness,
    two_opt_improve,
    verify_tsp_tour,
    verify_vrp_solution,
)
from week04.energy_model import (
    EnergyModelConfig,
    PathEnergy,
    SegmentEnergy,
    battery_budget_wh,
    path_energy,
    segment_energy,
    turn_energy,
)
from week04.mission import (
    EdgeRoute,
    InspectionMission,
    MissionConfig,
    build_energy_matrix,
    build_inspection_mission,
    solve_sorties,
    verify_mission_edges,
    verify_sortie_result,
)
from planners.smoothing import (
    SMOOTH_METHODS,
    check_clearance_2d,
    simplify_path,
    smooth_path,
)
from planners.types import PlanResult, SmoothResult
from week05.coverage import (
    CoverageConfig,
    CoverageResult,
    build_capg_coverage,
    build_zigzag_coverage,
    compare_coverage,
)


__all__ = [
    "BoustrophedonCell",
    "CPPPlan",
    "CPPSortie",
    "ClearanceReport",
    "CoverageConfig",
    "CoverageResult",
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
    "EdgeRoute",
    "EnergyModelConfig",
    "InspectionMission",
    "MissionConfig",
    "PathEnergy",
    "SegmentEnergy",
    "astar_2d",
    "astar_3d",
    "build_capg_coverage",
    "build_zigzag_coverage",
    "compare_coverage",
    "build_euclidean_matrix",
    "build_energy_matrix",
    "build_inspection_mission",
    "build_slope_energy_matrix",
    "check_clearance_2d",
    "compute_gap_percent",
    "compute_swath_spacing",
    "battery_budget_wh",
    "dijkstra_2d",
    "optimize_cpp_heading",
    "plan_2d",
    "plan_3d",
    "plan_cpp_2d",
    "path_energy",
    "point_clearance_2d",
    "point_is_free_3d",
    "resolve_swath_params",
    "rrt_star_2d",
    "rrt_star_3d",
    "segment_clearance_2d",
    "segment_is_free_2d",
    "segment_is_free_3d",
    "segment_energy",
    "simplify_path",
    "smooth_path",
    "solve_tsp_ga",
    "solve_tsp_multistart_2opt",
    "solve_tsp_nn_2opt",
    "solve_vrp_ortools",
    "solve_sorties",
    "split_cpp_into_sorties",
    "theta_star_2d",
    "theta_star_3d",
    "tour_fitness",
    "two_opt_improve",
    "turn_energy",
    "verify_tsp_tour",
    "verify_vrp_solution",
    "verify_mission_edges",
    "verify_sortie_result",
]
