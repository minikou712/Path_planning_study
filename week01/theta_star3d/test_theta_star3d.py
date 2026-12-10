import unittest
from math import dist

from week01.theta_star3d.animate_theta_star3d import EXAMPLE_GRID, GOAL, START, line_of_sight, search


class ThetaStar3DTests(unittest.TestCase):
    def test_open_volume_connects_start_and_goal_directly(self):
        grid = (("...", "..."),) * 2
        start, goal = (0, 0, 0), (2, 1, 1)
        self.assertEqual(search(grid, start, goal)[0], [start, goal])

    def test_segment_touching_voxel_at_corner_is_blocked_in_both_directions(self):
        grid = (("..", ".#"), ("..", ".."))
        start, goal = (0, 0, 0), (1, 1, 1)
        self.assertFalse(line_of_sight(grid, start, goal))
        self.assertFalse(line_of_sight(grid, goal, start))

    def test_axis_aligned_segment_hits_wall(self):
        self.assertFalse(line_of_sight(EXAMPLE_GRID, START, GOAL))

    def test_wall_demo_is_shorter_than_six_neighbor_astar(self):
        path, expanded = search(EXAMPLE_GRID, START, GOAL)
        self.assertEqual((path[0], path[-1]), (START, GOAL))
        self.assertEqual((expanded[0], expanded[-1]), (START, GOAL))
        self.assertTrue(all(line_of_sight(EXAMPLE_GRID, a, b) for a, b in zip(path, path[1:])))
        self.assertLess(sum(dist(a, b) for a, b in zip(path, path[1:])), 10)

    def test_full_height_wall_remains_impassable(self):
        sealed = (EXAMPLE_GRID[0],) * 3
        self.assertIsNone(search(sealed, START, GOAL)[0])
