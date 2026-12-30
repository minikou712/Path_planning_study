# Mountain PV Paper Fusion Implementation Plan

> For agentic workers: REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Turn the existing Week 4 synthetic mountain PV scene into a reproducible paper-aligned planning baseline that evaluates physical energy, terrain-aware directed transitions, and sortie budgets.

**Architecture:** Add a focused Week 4 energy module that is independent of Plotly and OR-Tools. Add a mission adapter that converts scene inspection points into a directed energy matrix and reuses the existing Week 3 VRP solver for multi-sortie scheduling. Add tests for physical formulas, asymmetry, safety, and battery feasibility before updating project documentation.

**Tech Stack:** Python 3.12+ standard library for the core model, existing week04.mountain_pv_scene, existing week03.vrp_ortools.multi_sortie_vrp, unittest, optional OR-Tools only at solver execution time.

**Spec:** E:/project/Mizuki-Content/posts/uav_capg_paper_reading/index.md and E:/project/Mizuki-Content/posts/path_planning_study/index.md.

## Global Constraints

- Preserve the existing Week 1–3 public APIs and test behavior.
- Keep core model imports free of Plotly and OR-Tools dependencies.
- Use SI units internally and expose energy in Wh.
- Reject non-finite values and invalid negative parameters at public boundaries.
- Keep all generated experiments deterministic when a seed is supplied.
- Validate every planned segment against the scene terrain, obstacle, and no-fly-zone checks before reporting it as executable.

---

### Task 1: Implement the unified physical energy engine

**Files:**
- Create: week04/energy_model.py
- Create: week04/test_energy_model.py

**Interfaces:**
- EnergyModelConfig
- SegmentEnergy
- PathEnergy
- segment_energy(start, end, config=...)
- path_energy(points, config=..., closed=False)
- turn_energy(delta_heading_deg, config=...)
- battery_budget_wh(config)

- [x] Write tests for horizontal cruise, asymmetric climb/descent, lower power clamp, turn cost, closed paths, and the 70% battery budget.
- [x] Run python -B -m unittest week04.test_energy_model -v and confirm the new tests fail because the module does not exist.
- [x] Implement validated dataclasses and the four-component power integration using the CAPG coefficients from the reading notes. Use constant horizontal and vertical speeds, integrate segment duration, and convert Joules to Wh.
- [x] Include turn energy using P_turn * |delta_heading| / omega_turn and expose component totals in the result dataclasses.
- [x] Run the focused tests and then python -B -m unittest discover -s week04 -p 'test_*.py' -v.

### Task 2: Build a scene-aware directed inspection matrix

**Files:**
- Create: week04/mission.py
- Create: week04/test_mission.py

**Interfaces:**
- InspectionMission
- build_inspection_mission(scene, config=...)
- build_energy_matrix(mission)
- verify_mission_edges(mission)

- [x] Test depot plus 60 inspection points, directed matrix shape, asymmetric uphill/downhill costs, and rejection of obstacle or no-fly-zone crossings.
- [x] Implement the mission adapter using Fault.p_inspect as the service point and the scene depot as node 0. Build each directed edge from segment_energy, mark unsafe edges as inf, and preserve edge diagnostics.
- [x] Add a deterministic high-altitude visibility-graph fallback around no-fly-zone corners when a direct edge is unsafe, keeping this first slice explicit and testable.
- [x] Run focused mission tests and existing Week 4 scene tests.

### Task 3: Reuse the existing VRP solver for energy-bounded sorties

**Files:**
- Modify: week04/mission.py
- Modify: week04/test_mission.py
- Modify: planners/__init__.py

- [x] Add a mission-level solve_sorties entry point that converts Wh to the integer cost matrix expected by the Week 3 solver and applies the 70% battery budget.
- [x] Verify that every returned route starts and ends at the depot, visits every inspection node once, stays within the energy limit, and contains no inf edge.
- [x] Keep OR-Tools imported lazily so matrix construction and tests run in the standard-library environment.
- [x] Run the full test suite with the default Python interpreter and the OR-Tools Week 3 suite under the Anaconda environment.

### Task 4: Add paper-aligned experiment output and documentation

**Files:**
- Create: week04/run_mountain_mission.py
- Modify: PLAN.md
- Modify: README.md

- [x] Add a CLI that builds the fixed-seed scene, prints energy components and sortie summaries, and optionally writes a JSON report.
- [x] Record the synthetic-scene assumptions and distinguish them from measured paper data.
- [x] Add reproducible commands and mark the new acceptance criteria in the project plan.
- [x] Run the CLI, inspect the JSON report, and run all tests before completion.
