import math
import unittest

from week02.benchmark_map import BENCHMARK_GRID, GOAL, START, path_length, segment_is_free
from week02.rrt_star.animate_rrt_star import search


class RRTStarTests(unittest.TestCase):
    def test_finds_collision_free_path_on_benchmark_map(self):
        result = search(BENCHMARK_GRID, START, GOAL, seed=42)
        self.assertIsNotNone(result.path)
        self.assertEqual(result.path[0], (float(START[0]), float(START[1])))
        self.assertEqual(result.path[-1], (float(GOAL[0]), float(GOAL[1])))
        for a, b in zip(result.path, result.path[1:]):
            self.assertTrue(segment_is_free(a, b, BENCHMARK_GRID, clearance_margin=0.0))
        self.assertAlmostEqual(result.cost, path_length(result.path, resolution=1.0), places=9)

    def test_same_seed_is_deterministic(self):
        first = search(BENCHMARK_GRID, START, GOAL, max_iter=800, seed=7)
        second = search(BENCHMARK_GRID, START, GOAL, max_iter=800, seed=7)
        self.assertEqual(first.path, second.path)
        self.assertEqual(first.cost, second.cost)

    def test_start_equals_goal(self):
        result = search(BENCHMARK_GRID, START, START, seed=0)
        self.assertEqual(result.path, [(float(START[0]), float(START[1]))])
        self.assertEqual(result.cost, 0.0)
        self.assertEqual(result.iterations_run, 0)

    def test_invalid_start_or_goal_returns_none(self):
        # (0, 5) is inside Block 1 obstacle; (-2, 0) is out of bounds.
        for s, g in [((0, 5), GOAL), (START, (0, 5)), ((-2, 0), GOAL), (START, (25, 25))]:
            result = search(BENCHMARK_GRID, s, g, max_iter=200, seed=0)
            self.assertIsNone(result.path)
            self.assertIsNone(result.cost)

    def test_sealed_map_returns_none(self):
        sealed = (
            "..#..",
            "..#..",
            "..#..",
            "..#..",
            "..#..",
        )
        result = search(sealed, (2, 0), (2, 4), max_iter=300, seed=0)
        self.assertIsNone(result.path)
        self.assertIsNone(result.cost)

    def test_rewiring_propagates_descendant_costs(self):
        open_grid = ("." * 10,) * 10
        result = search(
            open_grid,
            (0, 0),
            (9, 9),
            max_iter=400,
            step_size=1.5,
            rewire_radius=3.5,
            seed=11,
            record_history=True,
        )
        self.assertIsNotNone(result.path)
        total_rewires = sum(len(event.rewired_edges) for event in result.history)
        self.assertGreater(total_rewires, 0)

        # Every node's recorded cost must equal the exact path length back to root.
        for idx in range(len(result.nodes)):
            cur = idx
            accumulated = 0.0
            visited = set()
            while result.parents[cur] is not None:
                self.assertNotIn(cur, visited)
                visited.add(cur)
                parent = result.parents[cur]
                accumulated += math.dist(result.nodes[cur], result.nodes[parent])
                cur = parent
            self.assertEqual(cur, 0)
            self.assertAlmostEqual(result.costs[idx], accumulated, places=9)

    def test_clearance_margin_is_respected(self):
        result = search(
            BENCHMARK_GRID,
            START,
            GOAL,
            max_iter=1500,
            clearance_margin=0.35,
            seed=42,
        )
        self.assertIsNotNone(result.path)
        for a, b in zip(result.path, result.path[1:]):
            self.assertTrue(segment_is_free(a, b, BENCHMARK_GRID, clearance_margin=0.35))
