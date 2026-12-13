"""第 3 周任务级规划统一封装接口：光伏 2D CPP、GA/2-opt TSP 与 OR-Tools 多架次 VRP。"""

from week03.cpp.pv_cpp import (
    BoustrophedonCell,
    CPPPlan,
    CPPSortie,
    HeadingSweepResult,
    SortieSplitResult,
    compute_swath_spacing,
    generate_cpp_path as plan_cpp_2d,
    optimize_heading as optimize_cpp_heading,
    resolve_swath_params,
    split_cpp_into_sorties,
)
from week03.tsp_ga.ga_tsp import (
    TSPResult,
    build_euclidean_matrix,
    solve_tsp_ga,
    solve_tsp_nn_2opt,
    two_opt_improve,
)
from week03.vrp_ortools.multi_sortie_vrp import (
    VRPResult,
    VRPSortie,
    solve_multi_sortie_vrp as solve_vrp_ortools,
    verify_vrp_solution,
)


__all__ = [
    "BoustrophedonCell",
    "CPPPlan",
    "CPPSortie",
    "HeadingSweepResult",
    "SortieSplitResult",
    "TSPResult",
    "VRPResult",
    "VRPSortie",
    "build_euclidean_matrix",
    "compute_swath_spacing",
    "optimize_cpp_heading",
    "plan_cpp_2d",
    "resolve_swath_params",
    "solve_tsp_ga",
    "solve_tsp_nn_2opt",
    "solve_vrp_ortools",
    "split_cpp_into_sorties",
    "two_opt_improve",
    "verify_vrp_solution",
]
