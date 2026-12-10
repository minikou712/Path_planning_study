import math
import unittest

from week02.benchmark_map import (
    BENCHMARK_GRID,
    GOAL,
    RESOLUTION,
    START,
    extract_obstacles,
    path_length,
    point_clearance,
    point_in_bounds,
    segment_clearance,
    segment_is_free,
)


class BenchmarkMapTests(unittest.TestCase):
    def test_benchmark_grid_dimensions_and_endpoints(self):
        self.assertEqual(len(BENCHMARK_GRID), 20)
        self.assertTrue(all(len(row) == 20 for row in BENCHMARK_GRID))
        self.assertEqual(RESOLUTION, 1.0)
        self.assertEqual(START, (1, 1))
        self.assertEqual(GOAL, (18, 18))
        self.assertNotEqual(BENCHMARK_GRID[START[0]][START[1]], "#")
        self.assertNotEqual(BENCHMARK_GRID[GOAL[0]][GOAL[1]], "#")
        self.assertGreaterEqual(point_clearance(START, BENCHMARK_GRID), 0.5)
        self.assertGreaterEqual(point_clearance(GOAL, BENCHMARK_GRID), 0.5)
        self.assertGreater(len(extract_obstacles(BENCHMARK_GRID)), 0)

    def test_point_clearance_free_boundary_inside_and_oob(self):
        grid = (".#", "..")
        self.assertAlmostEqual(point_clearance((0.0, 0.0), grid), 0.5, places=9)
        self.assertAlmostEqual(
            point_clearance((1.0, 0.0), grid), math.hypot(0.5, 0.5), places=9
        )
        self.assertAlmostEqual(point_clearance((0.0, 0.5), grid), 0.0, places=9)
        self.assertAlmostEqual(point_clearance((0.0, 1.0), grid), -0.5, places=9)
        self.assertTrue(point_in_bounds((0.0, 0.0), grid))
        self.assertFalse(point_in_bounds((-0.6, 0.0), grid))
        self.assertLess(point_clearance((-0.6, 0.0), grid), 0.0)

    def test_segment_clearance_detects_corner_graze_and_crossing(self):
        grid = (".#", "..")
        # Diagonal from (0, 0) to (1, 1) passes directly through corner (0.5, 0.5) of obstacle (0, 1).
        self.assertAlmostEqual(segment_clearance((0.0, 0.0), (1.0, 1.0), grid), 0.0, places=9)
        self.assertFalse(segment_is_free((0.0, 0.0), (1.0, 1.0), grid, clearance_margin=0.0))

        # Horizontal segment along row 1 stays 0.5 m clear of obstacle (0, 1).
        self.assertAlmostEqual(segment_clearance((1.0, 0.0), (1.0, 1.0), grid), 0.5, places=9)
        self.assertTrue(segment_is_free((1.0, 0.0), (1.0, 1.0), grid, clearance_margin=0.25))
        self.assertFalse(segment_is_free((1.0, 0.0), (1.0, 1.0), grid, clearance_margin=0.5))

    def test_segment_clearance_matches_exact_distance_to_obstacle_corner(self):
        grid = ("...", ".#.", "...")
        self.assertAlmostEqual(segment_clearance((0.0, 0.0), (0.0, 2.0), grid), 0.5, places=9)
        self.assertLessEqual(segment_clearance((0.0, 2.0), (2.0, 0.0), grid), 0.0)
        self.assertFalse(segment_is_free((0.0, 2.0), (2.0, 0.0), grid))

    def test_path_length_scales_by_resolution(self):
        self.assertAlmostEqual(path_length([(0.0, 0.0), (3.0, 4.0)], resolution=1.0), 5.0, places=9)
        self.assertAlmostEqual(path_length([(0.0, 0.0), (3.0, 4.0)], resolution=2.0), 10.0, places=9)
        self.assertEqual(path_length([(1.0, 1.0)]), 0.0)
        self.assertEqual(path_length([]), 0.0)
