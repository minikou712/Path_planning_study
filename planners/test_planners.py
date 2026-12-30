import unittest

from week02.benchmark3d.scene3d import GOAL_3D, SCENE_3D, START_3D
from week02.benchmark_map import BENCHMARK_GRID, GOAL, START


class Planners2DTests(unittest.TestCase):
    def test_all_2d_planners_and_dispatcher_on_benchmark_map(self):
        from planners import (
            METHODS_2D,
            PlanResult,
            astar_2d,
            dijkstra_2d,
            plan_2d,
            rrt_star_2d,
            segment_is_free_2d,
            theta_star_2d,
        )

        self.assertEqual(METHODS_2D, ("dijkstra", "astar", "theta_star", "rrt_star"))

        # Pass list[str] (unhashable) to verify automatic normalization.
        grid_list = list(BENCHMARK_GRID)
        dij = dijkstra_2d(grid_list, START, GOAL)
        ast = astar_2d(grid_list, START, GOAL)
        th = theta_star_2d(grid_list, START, GOAL)
        rrt = rrt_star_2d(grid_list, START, GOAL, max_iter=900, seed=42)

        for res in (dij, ast, th, rrt):
            self.assertIsInstance(res, PlanResult)
            self.assertTrue(res.success)
            self.assertEqual(res.dimension, 2)
            self.assertEqual(res.climb_m, 0.0)
            self.assertGreaterEqual(res.elapsed_ms, 0.0)
            self.assertGreater(res.expanded_count, 0)
            for a, b in zip(res.path, res.path[1:]):
                self.assertTrue(segment_is_free_2d(a, b, grid_list))

        self.assertAlmostEqual(dij.length_m, 50.0, places=9)
        self.assertAlmostEqual(ast.length_m, 50.0, places=9)
        self.assertLess(ast.expanded_count, dij.expanded_count)
        self.assertAlmostEqual(th.length_m, 41.63, delta=0.05)

        # Dispatcher supports case-insensitive method names and matches direct call.
        disp = plan_2d(grid_list, START, GOAL, method="  AStar ")
        self.assertEqual(disp.path, ast.path)
        self.assertEqual(disp.method, "astar")

    def test_2d_invalid_endpoints_return_failed_result_consistently(self):
        from planners import METHODS_2D, plan_2d

        # (0, 5) is an obstacle cell; (-1, 0) is out of bounds.
        for method in METHODS_2D:
            kwargs = {"max_iter": 100, "seed": 0} if method == "rrt_star" else {}
            for s, g in [((0, 5), GOAL), (START, (0, 5)), ((-1, 0), GOAL), (START, (0, 50))]:
                res = plan_2d(BENCHMARK_GRID, s, g, method=method, **kwargs)
                self.assertFalse(res.success, msg=f"{method} should fail for {s}->{g}")
                self.assertIsNone(res.path)
                self.assertIsNone(res.length_m)
                self.assertIsNone(res.climb_m)

    def test_2d_resolution_scaling_and_margin_conversion(self):
        from planners import astar_2d, rrt_star_2d, segment_clearance_2d

        mini = ["S...", ".##.", "...G"]
        r1 = astar_2d(mini, (0, 0), (2, 3), resolution_m=1.0)
        r2 = astar_2d(mini, (0, 0), (2, 3), resolution_m=2.5)
        self.assertAlmostEqual(r2.length_m, r1.length_m * 2.5, places=9)
        self.assertEqual(r2.resolution_m, 2.5)

        rrt = rrt_star_2d(
            BENCHMARK_GRID,
            START,
            GOAL,
            max_iter=1200,
            clearance_margin=0.7,
            resolution_m=2.0,
            seed=42,
        )
        self.assertTrue(rrt.success)
        for a, b in zip(rrt.path, rrt.path[1:]):
            self.assertGreater(segment_clearance_2d(a, b, BENCHMARK_GRID, resolution_m=2.0), 0.7)

    def test_2d_validation_errors(self):
        from planners import astar_2d, plan_2d

        with self.assertRaises(ValueError):
            plan_2d(BENCHMARK_GRID, START, GOAL, method="unknown")
        with self.assertRaises(ValueError):
            astar_2d([], (0, 0), (0, 0))
        with self.assertRaises(ValueError):
            astar_2d(["...", ".."], (0, 0), (1, 1))
        with self.assertRaises(ValueError):
            astar_2d([".."], (0, 0), (0, 1), resolution_m=0.0)
        with self.assertRaises(ValueError):
            astar_2d(["...", "..."], (0.5, 0.0), (1, 1))
        with self.assertRaises(ValueError):
            astar_2d([".."], (0, 0), (0, 1), resolution_m=float("nan"))
        with self.assertRaises(ValueError):
            astar_2d([".."], (0, 0), (0, 1), resolution_m=float("inf"))
        with self.assertRaises(ValueError):
            astar_2d([123], (0, 0), (0, 0))
        with self.assertRaises(ValueError):
            astar_2d([0], (0, 0), (0, 0))

    def test_2d_rejects_non_finite_string_points_and_negative_margins(self):
        from planners import point_clearance_2d, rrt_star_2d, segment_is_free_2d

        with self.assertRaises(ValueError):
            point_clearance_2d((float("nan"), 0.0), BENCHMARK_GRID)
        with self.assertRaises(ValueError):
            point_clearance_2d("12", BENCHMARK_GRID)
        with self.assertRaises(ValueError):
            segment_is_free_2d((float("inf"), 0.0), (1.0, 1.0), BENCHMARK_GRID)
        with self.assertRaises(ValueError):
            segment_is_free_2d((0, 0), (1, 1), BENCHMARK_GRID, clearance_margin=-0.1)
        with self.assertRaises(ValueError):
            rrt_star_2d(BENCHMARK_GRID, (0, 5), GOAL, clearance_margin=-1.0, max_iter=50)


class Planners3DTests(unittest.TestCase):
    def test_all_3d_planners_and_dispatcher_on_3d_scene(self):
        from planners import (
            METHODS_3D,
            astar_3d,
            plan_3d,
            rrt_star_3d,
            segment_is_free_3d,
            theta_star_3d,
        )

        self.assertEqual(METHODS_3D, ("astar", "theta_star", "rrt_star"))
        # Pass nested list[list[str]] to verify 3D normalization.
        scene_list = [list(layer) for layer in SCENE_3D]

        a3 = astar_3d(scene_list, START_3D, GOAL_3D)
        t3 = theta_star_3d(scene_list, START_3D, GOAL_3D)
        r3 = rrt_star_3d(scene_list, START_3D, GOAL_3D, max_iter=1000, seed=42)

        for res in (a3, t3, r3):
            self.assertTrue(res.success)
            self.assertEqual(res.dimension, 3)
            self.assertGreater(res.climb_m, 0.0)
            for p, q in zip(res.path, res.path[1:]):
                self.assertTrue(segment_is_free_3d(p, q, scene_list))

        self.assertAlmostEqual(a3.length_m, 22.0, places=9)
        self.assertAlmostEqual(t3.length_m, 14.97, delta=0.05)

        disp = plan_3d(scene_list, START_3D, GOAL_3D, method="Theta_Star", resolution_m=2.0)
        self.assertAlmostEqual(disp.length_m, t3.length_m * 2.0, places=9)
        self.assertAlmostEqual(disp.climb_m, t3.climb_m * 2.0, places=9)

    def test_3d_invalid_endpoints_and_validation_errors(self):
        from planners import METHODS_3D, astar_3d, plan_3d

        # (4, 2, 1) is inside the ridge wall.
        for method in METHODS_3D:
            kwargs = {"max_iter": 100, "seed": 0} if method == "rrt_star" else {}
            res = plan_3d(SCENE_3D, (4, 2, 1), GOAL_3D, method=method, **kwargs)
            self.assertFalse(res.success)
            self.assertIsNone(res.path)

        with self.assertRaises(ValueError):
            plan_3d(SCENE_3D, START_3D, GOAL_3D, method="dijkstra")
        with self.assertRaises(ValueError):
            astar_3d([], (0, 0, 0), (0, 0, 0))
        with self.assertRaises(ValueError):
            astar_3d(SCENE_3D, (1.5, 2, 1), GOAL_3D)


class SmoothingWrapperTests(unittest.TestCase):
    def test_smooth_path_pipeline_from_astar_result(self):
        from planners import SMOOTH_METHODS, SmoothResult, astar_2d, check_clearance_2d, smooth_path

        self.assertEqual(SMOOTH_METHODS, ("natural_cubic", "bspline", "safe_bspline"))
        grid_list = list(BENCHMARK_GRID)
        raw = astar_2d(grid_list, START, GOAL)

        cubic = smooth_path(raw.path, grid=grid_list, method="natural_cubic", safety_margin=0.25)
        self.assertIsInstance(cubic, SmoothResult)
        self.assertIsNotNone(cubic.clearance)
        self.assertFalse(cubic.clearance.is_collision_free)

        safe = smooth_path(raw.path, grid=grid_list, method="safe_bspline", safety_margin=0.25)
        self.assertTrue(safe.clearance.is_collision_free)
        self.assertTrue(safe.clearance.meets_safety_margin)
        self.assertGreaterEqual(safe.subdivisions, 1)

        # Standalone bspline works without grid (clearance=None).
        plain = smooth_path(raw.path, method="bspline")
        self.assertIsNone(plain.clearance)
        self.assertGreater(plain.length_m, 0.0)

        # check_clearance_2d accepts list[str].
        rep = check_clearance_2d(safe.curve, grid_list, safety_margin=0.25)
        self.assertTrue(rep.meets_safety_margin)

    def test_smooth_path_validation_errors(self):
        from planners import smooth_path

        with self.assertRaises(ValueError):
            smooth_path([(0, 0), (2, 0), (2, 2)], method="safe_bspline", grid=None)
        with self.assertRaises(ValueError):
            smooth_path([(0, 0), (2, 0)], method="catmull_rom")
        with self.assertRaises(ValueError):
            smooth_path([(0, 0), (2, 0)], method="bspline", resolution_m=-1.0)
        with self.assertRaises(ValueError):
            smooth_path(
                [(0, 0), (2, 0), (2, 2)],
                grid=BENCHMARK_GRID,
                method="safe_bspline",
                max_subdivisions=-1,
            )
        with self.assertRaises(ValueError):
            smooth_path(
                [(0, 5), (0, 6)],
                grid=BENCHMARK_GRID,
                method="bspline",
                safety_margin=-0.5,
            )
        with self.assertRaises(ValueError):
            smooth_path([(0, 0), (2, 0)], method="natural_cubic", samples_per_segment=0)
        with self.assertRaises(ValueError):
            smooth_path([(0, 0), (2, 0)], method="bspline", num_samples=1)


class MissionWrapperTests(unittest.TestCase):
    def test_top_level_week03_mission_exports_work(self):
        from planners import (
            BoustrophedonCell,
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
            verify_tsp_tour,
        )
        from week03.cpp.pv_cpp import DEPOT, NO_FLY_ZONES, PV_POLYGON
        from week03.tsp_ga.ga_tsp import generate_pv_fault_points

        fp, sp = compute_swath_spacing(35.0, 48.0, 0.70)
        self.assertGreater(fp, sp)
        sp2, fp2 = resolve_swath_params(altitude_m=35.0, hfov_deg=48.0, side_overlap=0.70)
        self.assertAlmostEqual(sp2, sp, places=9)
        self.assertAlmostEqual(fp2, fp, places=9)
        cpp = plan_cpp_2d(PV_POLYGON, NO_FLY_ZONES, swath_spacing=12.0, heading_deg=25.0)
        self.assertGreaterEqual(cpp.coverage_ratio, 0.95)
        self.assertEqual(len(cpp.cells), 4)
        self.assertIsInstance(cpp.cells[0], BoustrophedonCell)
        self.assertIsNotNone(optimize_cpp_heading)
        self.assertIsNotNone(split_cpp_into_sorties)
        self.assertIsNotNone(solve_vrp_ortools)

        pts = generate_pv_fault_points(n=12, seed=7)
        ga = solve_tsp_ga(pts, pop_size=40, generations=60, seed=7)
        nn = solve_tsp_nn_2opt(pts)
        ms = solve_tsp_multistart_2opt(pts, restarts=5, seed=7)
        ok, msg = verify_tsp_tour(ga.tour, n_points=12, depot=0)
        self.assertTrue(ok, msg=msg)
        self.assertGreater(nn.length_m, 0.0)
        self.assertLessEqual(ms.length_m, nn.length_m + 1e-9)
        self.assertGreater(tour_fitness(ga.length_m), 0.0)
        self.assertAlmostEqual(compute_gap_percent(105.0, 100.0), 5.0, places=9)
        slope_mat = build_slope_energy_matrix(((0.0, 0.0, 0.0), (50.0, 0.0, 15.0)))
        self.assertGreater(slope_mat[0][1], slope_mat[1][0])
        self.assertEqual(DEPOT, (0.0, 0.0))
