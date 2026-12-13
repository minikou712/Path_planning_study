# `planners/` Unified Wrapper Package Implementation Plan

> **For agentic workers:** Native inline TDD execution (`superpowers:executing-plans`).

**Goal:** Provide a clean, zero-dependency `planners/` facade package wrapping all Week 1 and Week 2 planners, smoothers, and clearance checks without modifying `week01/` or `week02/`.

**Tech Stack:** Python 3.12 standard library (`dataclasses`, `time`, `typing`, `unittest`).

**Spec:** `docs/superpowers/specs/2026-12-13-planners-package-design.md`

## Review Focus
1. Passing `list[str]` (unhashable) grids to 2D/3D planners, smoothers, and clearance checks — must normalize to `tuple` before reaching `@lru_cache` helpers.
2. Start or goal inside an obstacle or out of bounds passed to `week01` graph planners (`dijkstra_2d`, `astar_2d`, `theta_star_2d`, `astar_3d`, `theta_star_3d`) — wrapper must return `PlanResult(success=False, path=None)` consistently with RRT\*.
3. Non-positive `resolution_m <= 0`, empty/jagged grids, non-integer coordinates for grid-based planners, or unknown `method` — must raise descriptive `ValueError`.
4. `smooth_path(..., method="safe_bspline", grid=None)` — must raise `ValueError` clearly instead of `TypeError` deep inside `benchmark_map`.
5. `rrt_star_2d` with `resolution_m != 1.0` and `clearance_margin > 0` — converts meter margin to grid units before calling `week02.rrt_star` and scales `length_m` by `resolution_m`.

---

### Task 1: Core Types, Normalization & 2D/3D Planner Wrappers
- **Files:** `planners/__init__.py`, `planners/types.py`, `planners/grid2d.py`, `planners/grid3d.py`, `planners/smoothing.py`, `planners/test_planners.py`
- **TDD Step 1:** Write comprehensive failing tests in `planners/test_planners.py` covering:
  - Top-level `from planners import ...` for all 2D/3D planners, dispatchers, smoothers, clearance helpers, and result types;
  - `list[str]` and `tuple[str, ...]` grid support;
  - Exact parity on `week02` 20×20 benchmark map (`dijkstra_2d` 50.0 m, `astar_2d` 50.0 m, `theta_star_2d` ~41.63 m, `rrt_star_2d` collision-free) and `week02` 3D scene (`astar_3d` 22.0 m, `theta_star_3d` ~14.97 m, `rrt_star_3d` collision-free, `climb_m > 0`);
  - `plan_2d` / `plan_3d` method dispatching (case-insensitive) and invalid `method` raising `ValueError`;
  - Invalid/obstacle/OOB start & goal returning `success=False, path=None` across ALL 2D and 3D planners;
  - Empty/jagged grids, `resolution_m <= 0`, and non-integer coordinates on grid planners raising `ValueError`;
  - `smooth_path` for `"natural_cubic"`, `"bspline"`, `"safe_bspline"` (with A\* path piped in directly), `grid=None` validation, and `check_clearance_2d` on `list[str]` grid;
  - `resolution_m=2.0` scaling `length_m` and `climb_m` accurately.
- **TDD Step 2:** Run `python -B -m unittest planners.test_planners -v` and confirm RED.
- **TDD Step 3:** Implement `planners/types.py`, `planners/grid2d.py`, `planners/grid3d.py`, `planners/smoothing.py`, `planners/__init__.py`.
- **TDD Step 4:** Run full `week01` + `week02` + `planners` test suites and confirm GREEN.

### Task 2: Fresh Independent Code Review, Docs Update & Study Bundle Refresh
- Dispatch fresh Pro reviewer subagent on `planners/`.
- Fix any Critical/Important findings via TDD.
- Update `README.md` with concise `planners` API quick-start examples and refresh `study_bundle.md` (also extending `scripts/export_study_bundle.py` to include `planners/`!).
