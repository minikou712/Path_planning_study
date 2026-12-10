import math
import unittest

from week01.astar.animate_astar import search as astar_search
from week02.benchmark_map import BENCHMARK_GRID, GOAL, START
from week02.smoothing.smooth_path import (
    check_curve_clearance,
    clamped_cubic_bspline,
    natural_cubic_spline,
    safe_clamped_bspline,
    simplify_collinear,
)


class SmoothingTests(unittest.TestCase):
    def test_simplify_collinear_removes_interior_grid_steps_and_duplicates(self):
        raw = [(0, 0), (1, 0), (2, 0), (2, 0), (2, 1), (2, 2)]
        self.assertEqual(simplify_collinear(raw), [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])

    def test_simplify_collinear_preserves_sharp_turns_on_short_segments(self):
        short_corner = [(0.0, 0.0), (1e-5, 0.0), (1e-5, 1e-5)]
        self.assertEqual(simplify_collinear(short_corner), short_corner)

    def test_natural_cubic_spline_interpolates_all_waypoints(self):
        waypoints = [(0.0, 0.0), (0.0, 4.0), (3.0, 4.0), (3.0, 8.0)]
        curve = natural_cubic_spline(waypoints, samples_per_segment=10)
        self.assertEqual(curve[0], waypoints[0])
        self.assertEqual(curve[-1], waypoints[-1])
        for wp in waypoints:
            min_d = min(math.dist(pt, wp) for pt in curve)
            self.assertLess(min_d, 1e-9)

    def test_natural_cubic_spline_handles_short_and_duplicate_paths(self):
        self.assertEqual(natural_cubic_spline([(1.0, 2.0)]), [(1.0, 2.0)])
        for waypoints in [
            [(0.0, 0.0), (4.0, 3.0)],
            [(0.0, 0.0), (2.0, 0.0), (2.0, 3.0)],
            [(0.0, 0.0), (0.0, 0.0), (2.0, 0.0), (2.0, 0.0), (2.0, 3.0)],
        ]:
            curve = natural_cubic_spline(waypoints, samples_per_segment=8)
            self.assertEqual(curve[0], waypoints[0])
            self.assertEqual(curve[-1], waypoints[-1])
            for wp in waypoints:
                self.assertLess(min(math.dist(pt, wp) for pt in curve), 1e-9)

    def test_clamped_bspline_preserves_endpoints_and_handles_short_and_duplicate_paths(self):
        for waypoints in [
            [(0.0, 0.0), (4.0, 3.0)],
            [(0.0, 0.0), (2.0, 0.0), (2.0, 3.0)],
            [(0.0, 0.0), (0.0, 0.0), (2.0, 0.0), (2.0, 0.0), (2.0, 3.0), (5.0, 3.0)],
        ]:
            curve = clamped_cubic_bspline(waypoints, num_samples=40)
            self.assertEqual(len(curve), 40)
            self.assertAlmostEqual(curve[0][0], waypoints[0][0], places=9)
            self.assertAlmostEqual(curve[0][1], waypoints[0][1], places=9)
            self.assertAlmostEqual(curve[-1][0], waypoints[-1][0], places=9)
            self.assertAlmostEqual(curve[-1][1], waypoints[-1][1], places=9)

    def test_check_curve_clearance_catches_corner_cutting_chord(self):
        # Both endpoints (0, 0) and (1, 1) are free with clearance 0.5,
        # but the chord between them hits the obstacle corner at (0.5, 0.5).
        grid = (".#", "..")
        report = check_curve_clearance([(0.0, 0.0), (1.0, 1.0)], grid, safety_margin=0.25)
        self.assertFalse(report.is_collision_free)
        self.assertFalse(report.meets_safety_margin)
        self.assertLessEqual(report.min_clearance_m, 0.0)
        self.assertGreater(len(report.collision_indices), 0)

    def test_safe_clamped_bspline_achieves_safety_margin_on_astar_benchmark_path(self):
        astar_path, _ = astar_search(BENCHMARK_GRID, START, GOAL)
        self.assertIsNotNone(astar_path)
        simplified = simplify_collinear(astar_path)
        curve, report, subdivisions = safe_clamped_bspline(
            simplified, BENCHMARK_GRID, safety_margin=0.25, max_subdivisions=4
        )
        self.assertGreater(len(curve), 50)
        self.assertTrue(report.is_collision_free)
        self.assertTrue(report.meets_safety_margin)
        self.assertGreaterEqual(report.min_clearance_m, 0.25)
        self.assertLessEqual(subdivisions, 4)

    def test_safe_clamped_bspline_terminates_cleanly_when_raw_path_violates_margin(self):
        # Obstacle at (0, 1) covers [-0.5, 0.5] x [0.5, 1.5].
        # Segment from (0.6, 0.0) to (0.6, 2.0) passes only 0.10 m below it.
        grid = (".#.", "...", "...")
        raw = [(0.6, 0.0), (0.6, 1.0), (0.6, 2.0)]
        curve, report, subdivisions = safe_clamped_bspline(
            raw, grid, safety_margin=0.25, max_subdivisions=3
        )
        self.assertGreater(len(curve), 20)
        self.assertEqual(subdivisions, 3)
        self.assertTrue(report.is_collision_free)
        self.assertFalse(report.meets_safety_margin)
        self.assertLess(report.min_clearance_m, 0.25)
