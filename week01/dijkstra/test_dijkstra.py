import unittest

from week01.dijkstra.animate_dijkstra import EXAMPLE_GRID, GOAL, START, neighbors, search


class DijkstraTests(unittest.TestCase):
    def test_expands_a_cell_at_distance_seven_before_the_goal(self):
        path, expanded = search(EXAMPLE_GRID, START, GOAL)
        self.assertEqual(len(path) - 1, 8)
        self.assertEqual((path[0], path[-1]), (START, GOAL))
        for current, following in zip(path, path[1:]):
            self.assertIn(following, neighbors(EXAMPLE_GRID, current))
        self.assertIn((1, 2), expanded[:-1])
        self.assertEqual(expanded[-1], GOAL)
        self.assertEqual(len(expanded), len(set(expanded)))

    def test_start_is_goal(self):
        self.assertEqual(
            search(EXAMPLE_GRID, START, START),
            ([START], [START]),
        )

    def test_blocked_grid_returns_no_path(self):
        blocked = (*EXAMPLE_GRID[:-1], ".#...")
        path, expanded = search(blocked, START, GOAL)
        self.assertIsNone(path)
        self.assertCountEqual(expanded, [(0, 0), (0, 1), (1, 0), (2, 0), (3, 0)])
