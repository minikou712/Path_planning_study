# Week 2: Sampling Planning (RRT*), Planner Benchmark & Spline Smoothing Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build Week 2's 2D RRT* planner, fixed-map multi-seed A*/Theta*/RRT* benchmark, pure-stdlib cubic/B-spline path smoothers with exact continuous clearance checking, Matplotlib visual outputs, and interactive chat demos.

**Architecture:** A shared `week02/benchmark_map.py` module defines the 20×20 benchmark grid (`1.0 m/cell`) and exact point/segment-to-AABB clearance geometry matching `week01`'s cell-center `[r±0.5, c±0.5]` convention. Three focused subpackages (`rrt_star`, `smoothing`, `benchmark`) keep all algorithms and tests pure Python standard library while lazily importing Matplotlib/NumPy/Pillow in visualization entrypoints.

**Tech Stack:** Python 3.12 standard library (core + `unittest`), Anaconda Python 3.13 (`numpy`, `matplotlib`, `PIL` for PNG/GIF export), inline HTML interactive widgets (via `generative_ui` at delivery).

**Spec:** `docs/superpowers/specs/2026-12-10-week02-sampling-smoothing-design.md`

## Global Constraints

- Core modules and all `unittest` suites must pass under default MSYS2 Python 3.12 (`python -B -m unittest ...`) with zero third-party imports at module level.
- Visualization scripts (`show_*` / `--save`) run under `D:\environment\anaconda3\python.exe` and lazily import `matplotlib` / `numpy` / `PIL` inside the display/export function.
- `week01` files are read-only; `week02/benchmark` imports `week01.astar.animate_astar.search` and `week01.theta_star.animate_theta_star.search` directly.
- Grid coordinates use `(row, col)` cell centers with `RESOLUTION = 1.0` m/cell; obstacle cell `(r, c)` occupies closed AABB `[r - 0.5, r + 0.5] × [c - 0.5, c + 0.5]`; map bounds are `[-0.5, rows - 0.5] × [-0.5, cols - 0.5]`.
- Workspace is not a Git repository; skip commit steps and verify via full `unittest` runs instead.

## Review Focus

1. **Duplicate or very short waypoint inputs (`len < 4`, repeated consecutive points)** passed to `natural_cubic_spline` or `clamped_cubic_bspline` — must not divide by zero or fail knot construction; deduplicate near-identical points and gracefully handle 2-point / 3-point paths.
2. **RRT\* subtree cost propagation after rewiring** — when rewiring changes `parent[nbr]`, descendants of `nbr` must also have their `costs` reduced so subsequent parent selection and goal cost reflect true path length.
3. **Start or goal inside an obstacle or out of map bounds** passed to `rrt_star.search` — must immediately return `path=None` rather than growing a tree from an invalid root.
4. **Corner-grazing spline chord between two free sample points** — `check_curve_clearance` must evaluate exact `segment_clearance(curve[i], curve[i+1])` in addition to `point_clearance`, so a chord cutting across a sharp obstacle corner is never falsely marked collision-free.
5. **Raw polyline already below `safety_margin`** passed to `safe_clamped_bspline` — must terminate cleanly at `max_subdivisions` and report accurate `ClearanceReport` without infinite loops or distorting points into obstacles.

---

### Task 1: Unified 20×20 Benchmark Map & Exact AABB Clearance

**Files:**
- Create: `week02/__init__.py`
- Create: `week02/benchmark_map.py`
- Test: `week02/test_benchmark_map.py`

**Interfaces:**
- Consumes: Python standard library (`math`, `functools`)
- Produces (`week02/benchmark_map.py`):
  - `RESOLUTION: float = 1.0`
  - `BENCHMARK_GRID: tuple[str, ...]` (20 rows × 20 cols, `START = (1, 1)`, `GOAL = (18, 18)`)
  - `START: tuple[int, int] = (1, 1)`
  - `GOAL: tuple[int, int] = (18, 18)`
  - `extract_obstacles(grid: tuple[str, ...]) -> tuple[tuple[int, int], ...]`
  - `point_in_bounds(point: tuple[float, float], grid: tuple[str, ...]) -> bool`
  - `point_clearance(point: tuple[float, float], grid: tuple[str, ...], resolution: float = RESOLUTION) -> float`
  - `segment_clearance(a: tuple[float, float], b: tuple[float, float], grid: tuple[str, ...], resolution: float = RESOLUTION) -> float`
  - `segment_is_free(a: tuple[float, float], b: tuple[float, float], grid: tuple[str, ...], clearance_margin: float = 0.0, resolution: float = RESOLUTION) -> bool`
  - `path_length(path: list[tuple[float, float]] | tuple[tuple[float, float], ...], resolution: float = RESOLUTION) -> float`

- [ ] **Step 1: Write failing tests in `week02/test_benchmark_map.py`**

Create `week02/__init__.py` (empty) and `week02/test_benchmark_map.py` covering:
- `test_benchmark_grid_dimensions_and_endpoints`: `len(BENCHMARK_GRID) == 20`, every row has length 20, `START == (1, 1)` and `GOAL == (18, 18)` are free cells with `point_clearance >= 0.5`.
- `test_point_clearance_free_boundary_inside_and_oob`: on `(".#", "..")`, `(0, 0)` has clearance `0.5`, `(1, 0)` has clearance `math.hypot(0.5, 0.5)`, `(0.0, 0.5)` has clearance `0.0`, `(0.0, 1.0)` has clearance `-0.5`, and `(-0.6, 0.0)` returns `< 0.0`.
- `test_segment_clearance_detects_corner_graze_and_crossing`: on `(".#", "..")`, diagonal `(0, 0) -> (1, 1)` touches the corner `(0.5, 0.5)` so `segment_clearance == 0.0` and `segment_is_free(..., 0.0)` is `False`; horizontal `(1, 0) -> (1, 1)` has `segment_clearance == 0.5` and `segment_is_free(..., 0.25)` is `True`.
- `test_segment_clearance_matches_exact_distance_to_obstacle_corner`: on `("...", ".#.", "...")`, segment `(0, 0) -> (0, 2)` has clearance `0.5`; diagonal `(0, 2) -> (2, 0)` passes through `(1, 1)` so `segment_clearance <= 0.0`.
- `test_path_length_scales_by_resolution`: `path_length([(0, 0), (3, 4)], resolution=1.0) == 5.0` and `resolution=2.0` gives `10.0`.

- [ ] **Step 2: Run test to verify it fails**

Run: `python -B -m unittest week02.test_benchmark_map -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'week02.benchmark_map'`).

- [ ] **Step 3: Implement `week02/benchmark_map.py`**

Implement the 20×20 `BENCHMARK_GRID` with three staggered obstacle blocks:
- Block 1: rows `0..12`, cols `5..6`
- Block 2: rows `6..19`, cols `11..12`
- Block 3: rows `10..13`, cols `15..17`

Implement cached `extract_obstacles(grid)` (`@lru_cache`), `point_in_bounds`, exact `point_to_aabb_signed_distance`, exact Liang–Barsky `segment_intersects_aabb` + endpoint/corner distance for `segment_clearance`, `segment_is_free` (`segment_clearance > clearance_margin`), and `path_length`.

- [ ] **Step 4: Run test to verify it passes**

Run: `python -B -m unittest week02.test_benchmark_map -v`
Expected: PASS (all tests OK).

---

### Task 2: 2D RRT* Core & Matplotlib Tree-Growth Animation

**Files:**
- Create: `week02/rrt_star/__init__.py`
- Create: `week02/rrt_star/animate_rrt_star.py`
- Test: `week02/rrt_star/test_rrt_star.py`

**Interfaces:**
- Consumes (`week02/benchmark_map.py`): `BENCHMARK_GRID`, `GOAL`, `RESOLUTION`, `START`, `path_length`, `point_clearance`, `segment_is_free`
- Produces (`week02/rrt_star/animate_rrt_star.py`):
  - `@dataclass(frozen=True) class StepEvent` (`iteration`, `sample_point`, `nearest_idx`, `new_point`, `added`, `new_idx`, `candidate_neighbors`, `chosen_parent_idx`, `rewired_edges`, `best_cost`, `best_path`)
  - `@dataclass class RRTStarResult` (`path`, `cost`, `nodes`, `parents`, `costs`, `iterations_run`, `first_solution_iter`, `history`)
  - `search(grid, start, goal, *, max_iter=1500, step_size=1.8, goal_sample_rate=0.10, goal_tolerance=1.8, rewire_radius=3.5, clearance_margin=0.0, seed=42, record_history=False) -> RRTStarResult`
  - `show_search(output: Path | None, seed: int = 42, max_iter: int = 1200) -> None`
  - `main() -> None`

- [ ] **Step 1: Write failing tests in `week02/rrt_star/test_rrt_star.py`**

Create `week02/rrt_star/__init__.py` (empty) and `week02/rrt_star/test_rrt_star.py` covering:
- `test_finds_collision_free_path_on_benchmark_map`: `search(BENCHMARK_GRID, START, GOAL, seed=42)` returns a non-None `path` starting at `START`, ending at `GOAL`, with every segment `segment_is_free(a, b, BENCHMARK_GRID, 0.0)` true and `cost` matching `path_length(path, resolution=1.0)`.
- `test_same_seed_is_deterministic`: two calls with `seed=7` produce identical `path` and `cost`.
- `test_start_equals_goal`: returns `path=[START]`, `cost=0.0`, `iterations_run=0`.
- `test_invalid_start_or_goal_returns_none` *(Review Focus #3)*: obstacle start/goal or out-of-bounds start/goal returns `path=None`, `cost=None`.
- `test_sealed_map_returns_none`: grid with full vertical wall returns `path=None`.
- `test_rewiring_propagates_descendant_costs` *(Review Focus #2)*: run `search` on an open `10×10` grid with `record_history=True`, assert at least one rewiring event occurs, and verify that for EVERY node `i` in `result.nodes`, `result.costs[i]` matches the sum of edge lengths along `parents` back to root (`abs(...) < 1e-9`).
- `test_clearance_margin_is_respected`: `search(BENCHMARK_GRID, START, GOAL, clearance_margin=0.35, seed=42)` returns a path where every segment satisfies `segment_is_free(a, b, BENCHMARK_GRID, 0.35)`.

- [ ] **Step 2: Run test to verify it fails**

Run: `python -B -m unittest week02.rrt_star.test_rrt_star -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'week02.rrt_star.animate_rrt_star'`).

- [ ] **Step 3: Implement `week02/rrt_star/animate_rrt_star.py`**

Implement:
- Chinese module docstring explaining RRT* sampling, steering, choose-parent, rewiring, and CLI usage.
- Independent `random.Random(seed)` sampling over `[0, rows - 1] × [0, cols - 1]` with `goal_sample_rate`.
- Nearest-node search, `steer`, `choose_parent` within `rewire_radius`, and `rewire` with BFS/stack subtree cost propagation using an adjacency list `children: list[list[int]]`.
- Best goal connection tracking (supports improving goal cost across iterations even after first solution is found) and optional `record_history` event capture.
- Lazy-imported Matplotlib `show_search(output, seed, max_iter)` animating tree growth, active sample + neighbor radius circle, magenta rewired edges, and live best-path convergence (with frame subsampling so GIF renders smoothly in ~40–60 frames), plus CLI `--seed`, `--max-iter`, `--save`.

- [ ] **Step 4: Run test to verify it passes**

Run: `python -B -m unittest week02.rrt_star.test_rrt_star -v`
Expected: PASS (all tests OK).

---

### Task 3: Pure-Stdlib Spline Smoothers & Continuous Clearance Checker

**Files:**
- Create: `week02/smoothing/__init__.py`
- Create: `week02/smoothing/smooth_path.py`
- Test: `week02/smoothing/test_smoothing.py`

**Interfaces:**
- Consumes (`week02/benchmark_map.py`): `BENCHMARK_GRID`, `GOAL`, `RESOLUTION`, `START`, `path_length`, `point_clearance`, `segment_clearance`
- Produces (`week02/smoothing/smooth_path.py`):
  - `@dataclass(frozen=True) class ClearanceReport` (`is_collision_free`, `meets_safety_margin`, `min_clearance_m`, `worst_point`, `worst_index`, `collision_indices`, `margin_violation_indices`, `arc_lengths`, `clearances`, `curve_length_m`)
  - `simplify_collinear(waypoints: list[tuple[float, float]], eps: float = 1e-9) -> list[tuple[float, float]]`
  - `natural_cubic_spline(waypoints: list[tuple[float, float]], samples_per_segment: int = 20) -> list[tuple[float, float]]`
  - `clamped_cubic_bspline(waypoints: list[tuple[float, float]], num_samples: int = 240) -> list[tuple[float, float]]`
  - `check_curve_clearance(curve: list[tuple[float, float]], grid: tuple[str, ...], resolution: float = RESOLUTION, safety_margin: float = 0.25) -> ClearanceReport`
  - `safe_clamped_bspline(waypoints: list[tuple[float, float]], grid: tuple[str, ...], *, safety_margin: float = 0.25, resolution: float = RESOLUTION, max_subdivisions: int = 4, num_samples: int = 240) -> tuple[list[tuple[float, float]], ClearanceReport, int]`
  - `show_smoothing(output: Path | None, safety_margin: float = 0.25) -> None`
  - `main() -> None`

- [ ] **Step 1: Write failing tests in `week02/smoothing/test_smoothing.py`**

Create `week02/smoothing/__init__.py` (empty) and `week02/smoothing/test_smoothing.py` covering:
- `test_simplify_collinear_removes_interior_grid_steps_and_duplicates`: `[(0,0), (1,0), (2,0), (2,0), (2,1), (2,2)] -> [(0,0), (2,0), (2,2)]`.
- `test_natural_cubic_spline_interpolates_all_waypoints`: on a 4-point L/S path, every original waypoint appears in the spline output within `1e-9`, and endpoints match exactly.
- `test_clamped_bspline_preserves_endpoints_and_handles_short_and_duplicate_paths` *(Review Focus #1)*: works cleanly for 2-point, 3-point, and duplicate-point inputs without crashing; starts at `waypoints[0]` and ends at `waypoints[-1]`.
- `test_check_curve_clearance_catches_corner_cutting_chord` *(Review Focus #4)*: on `(".#", "..")`, a 2-point curve `[(0.0, 0.0), (1.0, 1.0)]` has both endpoints free (`clearance = 0.5`), yet `check_curve_clearance` detects the obstacle corner along the chord (`is_collision_free is False`, `min_clearance_m <= 0.0`).
- `test_safe_clamped_bspline_achieves_safety_margin_on_astar_benchmark_path`: run `week01.astar.animate_astar.search(BENCHMARK_GRID, START, GOAL)`, simplify collinear points, and verify `safe_clamped_bspline(..., safety_margin=0.25)` returns a curve with `report.is_collision_free is True` and `report.meets_safety_margin is True`.
- `test_safe_clamped_bspline_terminates_cleanly_when_raw_path_violates_margin` *(Review Focus #5)*: pass a raw path whose segment clearance is `0.10 m` with `safety_margin=0.25`; assert it terminates with `subdivisions == max_subdivisions`, `report.meets_safety_margin is False`, and `report.min_clearance_m < 0.25`.

- [ ] **Step 2: Run test to verify it fails**

Run: `python -B -m unittest week02.smoothing.test_smoothing -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'week02.smoothing.smooth_path'`).

- [ ] **Step 3: Implement `week02/smoothing/smooth_path.py`**

Implement:
- `simplify_collinear` (deduplicates consecutive points within `eps` and drops collinear interior points).
- `natural_cubic_spline`: chord-length parameterized `t`, pure-Python Thomas algorithm solving the tridiagonal system for second derivatives `M`, evaluates `row(t)` and `col(t)` cleanly (gracefully falls back to linear interpolation when `len(pts) == 2`).
- `clamped_cubic_bspline`: deduplicates consecutive points, clamps degree `p = min(3, n - 1)`, builds uniform clamped knot vector, evaluates via Cox–de Boor algorithm for `num_samples` parameter values from `0.0` to `1.0`.
- `check_curve_clearance`: computes `point_clearance` at every sample and `segment_clearance` on every consecutive chord `(curve[i], curve[i+1])`, assigning each sample `min(point_clearance, adjacent_segment_clearances)` so clearance profile and collision detection never miss inter-sample corner cuts.
- `safe_clamped_bspline`: iteratively checks `clamped_cubic_bspline`; when `not report.meets_safety_margin`, subdivides every control-polygon segment near violating curve points (or all segments on tight turns) by inserting midpoints, up to `max_subdivisions`, returning `(curve, report, subdivisions_used)`.
- Lazy-imported Matplotlib `show_smoothing(output, safety_margin)` drawing the 2-panel comparison figure: Left panel = 20×20 map + simplified A\* raw polyline + Natural Cubic Spline + Vanilla Clamped B-Spline + Safe Refined B-Spline (marking collision/violation points and min-clearance circle); Right panel = Arc-length vs Clearance (`m`) profile with `0 m` and `safety_margin` threshold lines. Also prints a concise clearance summary table including an RRT\* (`clearance_margin=0.35`) comparison run.

- [ ] **Step 4: Run test to verify it passes**

Run: `python -B -m unittest week02.smoothing.test_smoothing -v`
Expected: PASS (all tests OK).

---

### Task 4: Fixed-Map Multi-Seed Planner Benchmark (A*, Theta*, RRT*)

**Files:**
- Create: `week02/benchmark/__init__.py`
- Create: `week02/benchmark/compare_planners.py`
- Test: `week02/benchmark/test_benchmark.py`

**Interfaces:**
- Consumes:
  - `week01.astar.animate_astar.search`
  - `week01.theta_star.animate_theta_star.search`
  - `week02.benchmark_map` (`BENCHMARK_GRID`, `GOAL`, `RESOLUTION`, `START`, `path_length`, `segment_is_free`)
  - `week02.rrt_star.animate_rrt_star.search`
- Produces (`week02/benchmark/compare_planners.py`):
  - `DEFAULT_SEEDS: tuple[int, ...] = tuple(range(10))`
  - `@dataclass(frozen=True) class PlannerSummary` (`name`, `runs`, `successes`, `success_rate`, `mean_length_m`, `std_length_m`, `min_length_m`, `max_length_m`, `mean_time_ms`, `median_time_ms`, `min_time_ms`, `max_time_ms`, `sample_paths`, `best_path`)
  - `@dataclass(frozen=True) class BenchmarkReport` (`map_rows`, `map_cols`, `resolution_m`, `start`, `goal`, `seeds`, `timing_note`, `summaries`)
  - `run_benchmark(grid=BENCHMARK_GRID, start=START, goal=GOAL, *, seeds=DEFAULT_SEEDS, rrt_max_iter=1500, rrt_step_size=1.8, rrt_rewire_radius=3.5) -> BenchmarkReport`
  - `format_report(report: BenchmarkReport) -> str`
  - `plot_benchmark(report: BenchmarkReport, grid=BENCHMARK_GRID, output: Path | None = None) -> None`
  - `main() -> None`

- [ ] **Step 1: Write failing tests in `week02/benchmark/test_benchmark.py`**

Create `week02/benchmark/__init__.py` (empty) and `week02/benchmark/test_benchmark.py` covering:
- `test_run_benchmark_compares_all_three_planners`: runs `run_benchmark(seeds=(0, 1, 2), rrt_max_iter=900)`, asserts `summaries` has keys/names `["A*", "Theta*", "RRT*"]`, A\* and Theta\* have `success_rate == 1.0`, `Theta*` path length is strictly shorter than `A*`, and every reported path is collision-free (`segment_is_free(..., 0.0)`).
- `test_format_report_includes_required_acceptance_metadata`: verifies `format_report(report)` contains map dimensions (`20x20`), resolution (`1.0 m`), seed list, and timing methodology (`perf_counter`).

- [ ] **Step 2: Run test to verify it fails**

Run: `python -B -m unittest week02.benchmark.test_benchmark -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'week02.benchmark.compare_planners'`).

- [ ] **Step 3: Implement `week02/benchmark/compare_planners.py`**

Implement:
- `run_benchmark` timing strictly the single `search(...)` call with `time.perf_counter()` (`record_history=False` for RRT\*), collecting all 3 planners' `PlannerSummary` statistics (`statistics.mean`, `median`, `pstdev`).
- `format_report` printing a clean Markdown/ASCII table with Python version, map dimensions, resolution, seeds, timing note, success rate, path length stats, and runtime stats.
- Lazy-imported Matplotlib `plot_benchmark` creating a 2×2 figure: top-left A\*, top-right Theta\*, bottom-left RRT\* (all-seed translucent paths + highlighted shortest path), bottom-right grouped summary chart (path length & median runtime), with `--save` CLI support.

- [ ] **Step 4: Run test to verify it passes**

Run: `python -B -m unittest week02.benchmark.test_benchmark -v`
Expected: PASS (all tests OK).

---

### Task 5: End-to-End Verification, Visual Artifacts, `PLAN.md` Update & Interactive Demos

**Files:**
- Generate: `week02/outputs/rrt_star.gif`
- Generate: `week02/outputs/smoothing_clearance.png`
- Generate: `week02/outputs/benchmark_comparison.png`
- Modify: `PLAN.md` (check off Week 2 items and add a `## 第 2 周 · 验收记录与运行命令` section)

- [ ] **Step 1: Run full `week01` and `week02` test suites under MSYS2 Python 3.12**

Run:
```powershell
python -B -m unittest discover -s week01 -p "test_*.py" -v
python -B -m unittest discover -s week02 -p "test_*.py" -v
```
Expected: All tests in both `week01` and `week02` PASS with 0 errors and 0 failures.

- [ ] **Step 2: Generate visual artifacts and capture exact benchmark/clearance numbers under Anaconda Python**

Run:
```powershell
D:\environment\anaconda3\python.exe -B -m week02.rrt_star.animate_rrt_star --seed 42 --save week02/outputs/rrt_star.gif
D:\environment\anaconda3\python.exe -B -m week02.smoothing.smooth_path --save week02/outputs/smoothing_clearance.png
D:\environment\anaconda3\python.exe -B -m week02.benchmark.compare_planners --save week02/outputs/benchmark_comparison.png
```
Expected: All three files exist and are non-empty; console prints full benchmark and clearance tables.

- [ ] **Step 3: Visually inspect generated PNGs**

Use `read_file` on `week02/outputs/smoothing_clearance.png` and `week02/outputs/benchmark_comparison.png` to verify labels, legends, obstacle alignment, and readability (no overlapping text or clipped axes). Fix any visual glitches and regenerate if needed.

- [ ] **Step 4: Update `PLAN.md`**

Check off the two Week 2 checkboxes in `PLAN.md`, and append a concise `## 第 2 周 · 采样规划与轨迹平滑记录` section containing:
- Module table linking `week02/` scripts and `week02/outputs/` files;
- Map dimensions (`20×20`), resolution (`1.0 m/cell`), random seeds (`0..9`), and timing methodology (`time.perf_counter()`, pure search call);
- Exact observed A\* / Theta\* / RRT\* benchmark table and spline clearance results;
- Exact runnable commands for unit tests and visual scripts.

- [ ] **Step 5: Deliver interactive visualizations in chat**

Read `generative_ui` skill instructions and present two interactive visual demos grounded in the real Week 2 benchmark map & results:
1. Interactive RRT\* step-by-step tree growth / choose-parent / rewiring explorer;
2. Interactive spline smoothing & continuous clearance profile explorer (toggling Natural Cubic Spline vs Clamped B-Spline vs Safe Refined B-Spline and adjusting safety margin).
