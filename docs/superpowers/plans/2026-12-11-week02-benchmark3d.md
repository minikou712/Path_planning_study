# Week 2 Extension: 3D Planner Benchmark (3D A*, 3D Theta*, 3D RRT*) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans (Native TDD inline execution).

**Goal:** Add a 3D voxel benchmark scene, pure-stdlib 3D RRT*, and 3D A*/Theta*/RRT* comparison with Matplotlib 3D PNG/GIF outputs and an interactive Plotly 3D HTML view.

**Architecture:** `week02/benchmark3d/scene3d.py` defines a `14 × 10 × 7` `grid[z][y][x]` voxel scene and exact 3D Liang–Barsky AABB collision/clearance aligned with `week01`'s 3D planners. `rrt_star3d.py` implements pure-stdlib 3D RRT* with BFS subtree cost propagation and Matplotlib 3D GIF animation. `compare_3d.py` benchmarks `week01` 3D A*, `week01` 3D Theta*, and 3D RRT* across 10 fixed seeds and exports both a 4-panel Matplotlib 3D PNG and an interactive Plotly 3D HTML.

**Tech Stack:** Python 3.12 standard library (core + `unittest`), Anaconda Python 3.13 (`numpy`, `matplotlib`, `PIL`, `plotly`).

**Spec:** `docs/superpowers/specs/2026-12-11-week02-benchmark3d-design.md`

## Global Constraints
- Zero third-party imports at module top level in `week02/benchmark3d/*.py`; all `unittest` suites pass under MSYS2 Python 3.12.
- `week01` files remain unmodified.
- Voxel coordinates are `(x, y, z)`, grid indexed `grid[z][y][x]`, obstacle voxel occupies closed cube `[x-0.5, x+0.5] × [y-0.5, y+0.5] × [z-0.5, z+0.5]`.

## Review Focus
1. **3D corner/edge-grazing segment parity with `week01` 3D `line_of_sight`** — diagonal `(0,0,0) -> (1,1,1)` touching obstacle `(1,1,0)` at edge/corner must be rejected (`segment_is_free_3d == False`).
2. **3D RRT\* invalid/OOB start or goal** — immediately returns `path=None` without crashing.
3. **3D RRT\* rewiring subtree cost propagation** — every node's `costs[i]` matches exact sum of 3D edge lengths back to root after rewiring.
4. **3D climb metric accuracy** — `total_climb_3d` sums only positive `Δz` segments (`max(0, z2 - z1)`), ignoring descents.

---

### Task 1: 3D Voxel Benchmark Scene & Exact 3D AABB Geometry (`week02/benchmark3d/scene3d.py`)
- **Files:** `week02/benchmark3d/__init__.py`, `week02/benchmark3d/scene3d.py`, `week02/benchmark3d/test_benchmark3d.py`
- **Produces:** `RESOLUTION`, `SCENE_3D`, `START_3D`, `GOAL_3D`, `scene_shape`, `extract_voxels`, `point_in_bounds_3d`, `point_is_free_3d`, `segment_is_free_3d`, `path_length_3d`, `total_climb_3d`.
- **TDD:** Write failing tests for scene dimensions (`14×10×7`), free start/goal, 3D corner/edge-graze rejection parity with `week01.theta_star3d.animate_theta_star3d.line_of_sight`, OOB rejection, `path_length_3d`, and `total_climb_3d` -> verify RED -> implement -> verify GREEN.

### Task 2: Pure-Stdlib 3D RRT* & Matplotlib 3D Animation (`week02/benchmark3d/rrt_star3d.py`)
- **Files:** `week02/benchmark3d/rrt_star3d.py`, extend `week02/benchmark3d/test_benchmark3d.py`
- **Produces:** `StepEvent3D`, `RRTStar3DResult`, `search(...)`, `show_search(...)`, `main()`.
- **TDD:** Write failing tests for finding collision-free 3D path on `SCENE_3D`, same-seed determinism, `start == goal`, invalid/OOB start/goal, sealed 3D wall returning `None`, and exact subtree cost propagation after rewiring -> verify RED -> implement -> verify GREEN.

### Task 3: 3D Three-Algorithm Benchmark & Visual Exports (`week02/benchmark3d/compare_3d.py`)
- **Files:** `week02/benchmark3d/compare_3d.py`, extend `week02/benchmark3d/test_benchmark3d.py`
- **Produces:** `DEFAULT_SEEDS`, `PlannerSummary3D`, `BenchmarkReport3D`, `run_benchmark_3d`, `format_report_3d`, `plot_benchmark_3d`, `export_plotly_3d`, `main()`.
- **TDD:** Write failing tests verifying all 3 planners (`3D A*`, `3D Theta*`, `3D RRT*`) succeed on `SCENE_3D`, `3D Theta*` is shorter than `3D A*`, all paths pass `segment_is_free_3d`, and formatted report includes dimensions/resolution/seeds/`perf_counter` -> verify RED -> implement -> verify GREEN.

### Task 4: Full Verification, Visual Artifact Inspection, Independent Review & Docs Update
- Run full `week01` + `week02` `unittest` suites under MSYS2 Python 3.12.
- Run Anaconda Python to generate `week02/outputs/rrt_star3d.gif`, `week02/outputs/benchmark_3d_comparison.png`, and `week02/outputs/benchmark_3d_interactive.html`.
- Inspect `benchmark_3d_comparison.png` via `read_file` to verify 3D clarity and zero overlapping text.
- Dispatch fresh Pro code reviewer subagent on `week02/benchmark3d/`, fix any Critical/Important findings via TDD.
- Update `PLAN.md` and `README.md` with 3D benchmark numbers, outputs, and CLI commands.
