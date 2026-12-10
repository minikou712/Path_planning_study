import unittest

from week01.astar.animate_astar import EXAMPLE_GRID, GOAL, START, neighbors, search


class SearchTests(unittest.TestCase):
    def test_shortest_path_and_expansion_order_on_example(self):
        path, expanded = search(EXAMPLE_GRID, START, GOAL)

        self.assertEqual(len(path) - 1, 8)
        self.assertEqual((path[0], path[-1]), (START, GOAL))
        for current, following in zip(path, path[1:]):
            self.assertIn(following, neighbors(EXAMPLE_GRID, current))
        self.assertEqual((expanded[0], expanded[-1]), (START, GOAL))
        self.assertEqual(len(expanded), len(set(expanded)))
        self.assertTrue(set(path).issubset(expanded))

    def test_start_is_goal(self):
        self.assertEqual(search(EXAMPLE_GRID, START, START), ([START], [START]))

    def test_blocked_grid_exhausts_the_reachable_cells(self):
        blocked = (*EXAMPLE_GRID[:-1], ".#...")
        path, expanded = search(blocked, START, GOAL)

        self.assertIsNone(path)
        self.assertCountEqual(expanded, [(0, 0), (0, 1), (1, 0), (2, 0), (3, 0)])
