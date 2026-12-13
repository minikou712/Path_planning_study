# Week 3: PV 2D CPP, GA/2-opt TSP & OR-Tools Multi-Sortie VRP Implementation Plan

> **For agentic workers:** Native inline TDD execution (`superpowers:executing-plans`).

**Goal:** Implement Week 3's three modules (`week03/cpp/`, `week03/tsp_ga/`, `week03/vrp_ortools/`), install `ortools` in Anaconda `base`, connect core APIs to `planners/`, generate and inspect 3 visual artifacts, and update `PLAN.md`/`README.md`.

**Architecture:** `week03/cpp/pv_cpp.py` and `week03/tsp_ga/ga_tsp.py` are pure Python standard library (zero third-party imports at module level). `week03/vrp_ortools/multi_sortie_vrp.py` lazily imports `ortools.constraint_solver` so it can be imported cleanly even in Python 3.12 without `ortools`. All Matplotlib plotting is lazily imported and exports to `week03/outputs/`.

**Tech Stack:** Python 3.12 stdlib (`unittest`), Anaconda Python 3.13 (`ortools`, `numpy`, `matplotlib`).

**Spec:** `docs/superpowers/specs/2026-12-13-week03-cpp-tsp-vrp-design.md`

## Review Focus
1. **CPP zero-intrusion guarantee:** Every sweep segment AND every transition/sortie-return segment must stay strictly outside all raw `no_fly_zones` (and clear of buffered boundaries), including transitions across concave gaps or around NFZ corners.
2. **CPP infeasible sortie budget:** When a waypoint's round-trip from depot exceeds `max_sortie_length_m`, `split_cpp_into_sorties` must return `feasible=False` with a clear reason instead of infinite-looping.
3. **GA-TSP permutation validity:** Every individual after OX crossover and mutation must remain a strict permutation of `1..n-1` (no duplicates, no missing cities, depot `0` fixed at start and closed at end).
4. **VRP asymmetric cost & floating-point verification:** `solve_multi_sortie_vrp` must preserve `cost[i][j] != cost[j][i]` through `scale`, never truncate costs below actual float cost (`ceil`/safe scaling), and `verify_vrp_solution` must check true float costs against `max_sortie_cost`.
5. **VRP infeasible instances:** Single-node round-trip > `max_sortie_cost` or insufficient `max_vehicles` must cleanly return `feasible=False` with human-readable `reason`.

---

### Task 1: Environment Setup (`ortools` in Anaconda `base`)
- Install `ortools` into `D:\environment\anaconda3\python.exe` and verify `from ortools.constraint_solver import pywrapcp, routing_enums_pb2`.

### Task 2: PV 2D Coverage Path Planning (`week03/cpp/pv_cpp.py`)
- **Files:** `week03/__init__.py`, `week03/cpp/__init__.py`, `week03/cpp/pv_cpp.py`, `week03/cpp/test_cpp.py`
- **Produces:** `PV_POLYGON`, `NO_FLY_ZONES`, `DEPOT`, `compute_swath_spacing`, `generate_cpp_path`, `optimize_heading`, `split_cpp_into_sorties`, `plot_cpp_overview`, `main`.
- **TDD:** Write failing tests for camera swath formula, zero NFZ intrusion on sweep + transition segments, coverage ratio `>= 0.95` on flyable domain (`PV_POLYGON \ buffered_NFZ`), heading optimization finding shorter/fewer-turn heading than worst heading, multi-sortie closed-loop splitting respecting `max_sortie_length_m`, and infeasible sortie budget reporting -> RED -> implement -> GREEN.

### Task 3: Hand-Written GA + 2-opt for 30-Point TSP (`week03/tsp_ga/ga_tsp.py`)
- **Files:** `week03/tsp_ga/__init__.py`, `week03/tsp_ga/ga_tsp.py`, `week03/tsp_ga/test_ga_tsp.py`
- **Produces:** `generate_pv_fault_points`, `build_euclidean_matrix`, `tour_length`, `two_opt_improve`, `solve_tsp_ga`, `solve_tsp_nn_2opt`, `plot_tsp_comparison`, `main`.
- **TDD:** Write failing tests for valid closed permutation visiting every city once, deterministic seed reproducibility, monotonic non-increasing `best_history`, `two_opt_improve` never worsening a tour and untangling a crossing 4-node square, and GA+2-opt achieving tight gap on 30-point instance -> RED -> implement -> GREEN.

### Task 4: OR-Tools Multi-Sortie Asymmetric VRP (`week03/vrp_ortools/multi_sortie_vrp.py`)
- **Files:** `week03/vrp_ortools/__init__.py`, `week03/vrp_ortools/multi_sortie_vrp.py`, `week03/vrp_ortools/test_vrp.py`
- **Produces:** `generate_100pt_instance`, `generate_asymmetric_slope_instance`, `solve_multi_sortie_vrp`, `verify_vrp_solution`, `plot_vrp_results`, `main`.
- **TDD:** Write failing tests (with `@unittest.skipUnless(ORTOOLS_AVAILABLE, ...)`) for 100-point symmetric multi-sortie solution passing `verify_vrp_solution`, 12-point nonlinear slope asymmetric instance proving `cost(opt) < cost(reversed(opt))` and lower energy than symmetric Euclidean tour, and infeasible instances (both single-node overflow and tight `max_vehicles`) returning `feasible=False` -> RED -> implement -> GREEN.

### Task 5: Connect `planners/`, Generate & Inspect 3 PNGs, Code Review & Update Docs
- Export `plan_cpp_2d`, `solve_tsp_ga`, `solve_vrp_ortools` via `planners/mission.py` & `planners/__init__.py` with tests in `planners/test_planners.py`.
- Generate `week03/outputs/cpp_heading_and_sorties.png`, `week03/outputs/tsp_ga_convergence.png`, `week03/outputs/vrp_100pts_sorties.png` and visually inspect all 3 via `read_file`.
- Dispatch fresh Pro code reviewer on `week03/` and `planners/mission.py`; fix any Critical/Important findings via TDD.
- Run full test suites under both MSYS2 Python 3.12 and Anaconda Python 3.13; update `PLAN.md`, `README.md`, and `study_bundle.md`.
