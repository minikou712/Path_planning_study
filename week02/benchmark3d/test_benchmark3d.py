import math
import unittest

from week01.theta_star3d.animate_theta_star3d import line_of_sight as los_3d
from week02.benchmark3d.scene3d import (
    GOAL_3D,
    RESOLUTION,
    SCENE_3D,
    START_3D,
    extract_voxels,
    path_length_3d,
    point_in_bounds_3d,
    point_is_free_3d,
    scene_shape,
    segment_is_free_3d,
    total_climb_3d,
)


class Scene3DTests(unittest.TestCase):
    def test_scene_dimensions_and_free_endpoints(self):
        self.assertEqual(scene_shape(SCENE_3D), (14, 10, 7))
        self.assertEqual(RESOLUTION, 1.0)
        self.assertTrue(point_is_free_3d(START_3D, SCENE_3D))
        self.assertTrue(point_is_free_3d(GOAL_3D, SCENE_3D))
        self.assertGreater(len(extract_voxels(SCENE_3D)), 0)

    def test_corner_and_edge_grazing_matches_week01_theta_star3d_los(self):
        # Single obstacle at (x=1, y=1, z=0). Diagonal (0,0,0)->(1,1,1) touches corner (0.5,0.5,0.5).
        mini = (("..", ".#"), ("..", ".."))
        self.assertFalse(los_3d(mini, (0, 0, 0), (1, 1, 1)))
        self.assertFalse(segment_is_free_3d((0, 0, 0), (1, 1, 1), mini))
        self.assertFalse(segment_is_free_3d((1, 1, 1), (0, 0, 0), mini))

        # Segment strictly above obstacle at z=1 stays clear.
        self.assertTrue(los_3d(mini, (0, 0, 1), (1, 1, 1)))
        self.assertTrue(segment_is_free_3d((0, 0, 1), (1, 1, 1), mini))

        # Pure edge grazing in XY plane: (0,0,0)->(1,1,0) touches obstacle (1,0,0) along edge x=0.5, y=0.5.
        edge_grid = ((".#", ".."),)
        self.assertFalse(los_3d(edge_grid, (0, 0, 0), (1, 1, 0)))
        self.assertFalse(segment_is_free_3d((0, 0, 0), (1, 1, 0), edge_grid))
        self.assertFalse(segment_is_free_3d((1, 1, 0), (0, 0, 0), edge_grid))

        # Multi-voxel oblique grazing must remain symmetric and match week01 line_of_sight.
        rows = [["." for _ in range(4)] for _ in range(16)]
        rows[2][1] = "#"
        oblique_grid = (tuple("".join(r) for r in rows),)
        self.assertFalse(los_3d(oblique_grid, (0, 0, 0), (3, 15, 0)))
        self.assertFalse(los_3d(oblique_grid, (3, 15, 0), (0, 0, 0)))
        self.assertFalse(segment_is_free_3d((0, 0, 0), (3, 15, 0), oblique_grid))
        self.assertFalse(segment_is_free_3d((3, 15, 0), (0, 0, 0), oblique_grid))

    def test_out_of_bounds_points_and_segments_are_rejected(self):
        self.assertTrue(point_in_bounds_3d((0.0, 0.0, 0.0), SCENE_3D))
        self.assertFalse(point_in_bounds_3d((-0.6, 0.0, 0.0), SCENE_3D))
        self.assertFalse(point_is_free_3d((-0.6, 0.0, 0.0), SCENE_3D))
        self.assertFalse(segment_is_free_3d(START_3D, (20.0, 2.0, 1.0), SCENE_3D))

    def test_path_length_and_total_climb_metrics(self):
        path = [(0.0, 0.0, 0.0), (3.0, 4.0, 0.0), (3.0, 4.0, 2.5), (3.0, 4.0, 1.0)]
        self.assertAlmostEqual(path_length_3d(path), 5.0 + 2.5 + 1.5, places=9)
        self.assertAlmostEqual(path_length_3d(path, resolution=2.0), 18.0, places=9)
        # Only positive dz (+2.5) counts toward climb; descent (-1.5) is ignored.
        self.assertAlmostEqual(total_climb_3d(path), 2.5, places=9)
        self.assertAlmostEqual(total_climb_3d(path, resolution=2.0), 5.0, places=9)


class RRTStar3DTests(unittest.TestCase):
    def test_finds_collision_free_3d_path_on_scene(self):
        from week02.benchmark3d.rrt_star3d import search

        result = search(SCENE_3D, START_3D, GOAL_3D, max_iter=1200, seed=42)
        self.assertIsNotNone(result.path)
        self.assertEqual(result.path[0], tuple(float(v) for v in START_3D))
        self.assertEqual(result.path[-1], tuple(float(v) for v in GOAL_3D))
        for a, b in zip(result.path, result.path[1:]):
            self.assertTrue(segment_is_free_3d(a, b, SCENE_3D))
        self.assertAlmostEqual(result.cost, path_length_3d(result.path, resolution=1.0), places=9)

    def test_same_seed_is_deterministic(self):
        from week02.benchmark3d.rrt_star3d import search

        a = search(SCENE_3D, START_3D, GOAL_3D, max_iter=500, seed=7)
        b = search(SCENE_3D, START_3D, GOAL_3D, max_iter=500, seed=7)
        self.assertEqual(a.path, b.path)
        self.assertEqual(a.cost, b.cost)

    def test_start_equals_goal(self):
        from week02.benchmark3d.rrt_star3d import search

        result = search(SCENE_3D, START_3D, START_3D, seed=0)
        self.assertEqual(result.path, [tuple(float(v) for v in START_3D)])
        self.assertEqual(result.cost, 0.0)
        self.assertEqual(result.iterations_run, 0)

    def test_invalid_start_or_goal_returns_none(self):
        from week02.benchmark3d.rrt_star3d import search

        # (4, 2, 1) is inside the ridge wall; (-1, 0, 0) is out of bounds.
        for s, g in [((4, 2, 1), GOAL_3D), (START_3D, (4, 2, 1)), ((-1, 0, 0), GOAL_3D)]:
            result = search(SCENE_3D, s, g, max_iter=150, seed=0)
            self.assertIsNone(result.path)
            self.assertIsNone(result.cost)

    def test_sealed_3d_wall_returns_none(self):
        from week02.benchmark3d.rrt_star3d import search

        sealed = (("..#..", "..#..", "..#.."),) * 3
        result = search(sealed, (0, 1, 1), (4, 1, 1), max_iter=250, seed=0)
        self.assertIsNone(result.path)
        self.assertIsNone(result.cost)

    def test_rewiring_propagates_3d_descendant_costs(self):
        from week02.benchmark3d.rrt_star3d import search

        open_vol = (("." * 6,) * 6,) * 4
        result = search(
            open_vol,
            (0, 0, 0),
            (5, 5, 3),
            max_iter=350,
            step_size=1.4,
            rewire_radius=2.8,
            seed=11,
            record_history=True,
        )
        self.assertIsNotNone(result.path)
        total_rewires = sum(len(ev.rewired_edges) for ev in result.history)
        self.assertGreater(total_rewires, 0)

        for idx in range(len(result.nodes)):
            cur = idx
            acc = 0.0
            seen = set()
            while result.parents[cur] is not None:
                self.assertNotIn(cur, seen)
                seen.add(cur)
                p = result.parents[cur]
                acc += math.dist(result.nodes[cur], result.nodes[p])
                cur = p
            self.assertEqual(cur, 0)
            self.assertAlmostEqual(result.costs[idx], acc, places=9)


class Benchmark3DTests(unittest.TestCase):
    def test_run_benchmark_3d_compares_all_three_planners(self):
        from week02.benchmark3d.compare_3d import run_benchmark_3d

        report = run_benchmark_3d(seeds=(0, 1, 2), rrt_max_iter=900)
        names = [s.name for s in report.summaries]
        self.assertEqual(names, ["3D A*", "3D Theta*", "3D RRT*"])

        by_name = {s.name: s for s in report.summaries}
        self.assertEqual(by_name["3D A*"].success_rate, 1.0)
        self.assertEqual(by_name["3D Theta*"].success_rate, 1.0)
        self.assertGreater(by_name["3D RRT*"].success_rate, 0.0)
        self.assertLess(by_name["3D Theta*"].mean_length_m, by_name["3D A*"].mean_length_m)

        for summary in report.summaries:
            self.assertIsNotNone(summary.best_path)
            self.assertGreater(summary.mean_climb_m, 0.0)
            for a, b in zip(summary.best_path, summary.best_path[1:]):
                self.assertTrue(segment_is_free_3d(a, b, SCENE_3D))

    def test_format_report_3d_contains_metadata_and_metrics(self):
        from week02.benchmark3d.compare_3d import format_report_3d, run_benchmark_3d

        report = run_benchmark_3d(seeds=(0, 1), rrt_max_iter=600)
        text = format_report_3d(report)
        self.assertIn("14x10x7", text)
        self.assertIn("1.0 m", text)
        self.assertIn("(0, 1)", text)
        self.assertIn("perf_counter", text)
        self.assertIn("3D A*", text)
        self.assertIn("3D Theta*", text)
        self.assertIn("3D RRT*", text)
