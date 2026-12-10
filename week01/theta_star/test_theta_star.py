import unittest
from math import dist

from week01.theta_star.animate_theta_star import DEMO_GRID, GOAL, START, line_of_sight, search


class LineOfSightTests(unittest.TestCase):
    def test_clear_sloping_segment_is_visible_in_both_directions(self):
        grid = ("....", "....", "....")
        self.assertTrue(line_of_sight(grid, (0, 0), (2, 3)))
        self.assertTrue(line_of_sight(grid, (2, 3), (0, 0)))

    def test_shallow_line_cannot_skip_a_touched_cell(self):
        grid = ("..#..", ".....")
        self.assertFalse(line_of_sight(grid, (0, 0), (1, 4)))
        self.assertFalse(line_of_sight(grid, (1, 4), (0, 0)))

    def test_segment_touching_blocked_corner_is_rejected(self):
        self.assertFalse(line_of_sight((".#", ".."), (0, 0), (1, 1)))


class ThetaStarTests(unittest.TestCase):
    def test_open_map_connects_start_and_goal_directly(self):
        grid = ("....", "....", "....")
        path, _ = search(grid, (0, 0), (2, 3))
        self.assertEqual(path, [(0, 0), (2, 3)])

    def test_demo_path_is_shorter_than_astar_on_same_map(self):
        path, _ = search(DEMO_GRID, START, GOAL)
        self.assertEqual((path[0], path[-1]), (START, GOAL))
        self.assertTrue(all(line_of_sight(DEMO_GRID, a, b) for a, b in zip(path, path[1:])))
        self.assertLess(sum(dist(a, b) for a, b in zip(path, path[1:])), 8)

    def test_closed_map_returns_no_route(self):
        path, _ = search(("..", "##", ".."), (0, 0), (2, 1))
        self.assertIsNone(path)

    def test_start_is_goal(self):
        self.assertEqual(search(DEMO_GRID, START, START), ([START], [START]))
