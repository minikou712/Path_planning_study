import unittest

from week01.grid import EXAMPLE_GRID, GOAL, START, neighbors


class NeighborsTests(unittest.TestCase):
    def test_open_cell_has_four_cardinal_neighbors(self):
        grid = ("...", "...", "...")
        self.assertCountEqual(neighbors(grid, (1, 1)), [(0, 1), (2, 1), (1, 0), (1, 2)])

    def test_top_left_corner_rejects_out_of_bounds_neighbors(self):
        self.assertCountEqual(neighbors(EXAMPLE_GRID, START), [(0, 1), (1, 0)])

    def test_obstacles_are_excluded(self):
        self.assertCountEqual(neighbors(EXAMPLE_GRID, GOAL), [(1, 4), (3, 4)])

    def test_goal_is_traversable(self):
        self.assertIn(GOAL, neighbors(EXAMPLE_GRID, (3, 4)))
