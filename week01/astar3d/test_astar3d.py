import unittest

from week01.astar3d.animate_astar3d import EXAMPLE_GRID, GOAL, START, search


class AStar3DTests(unittest.TestCase):
    def test_shortest_path_clears_wall(self):
        path, expanded = search(EXAMPLE_GRID, START, GOAL)

        self.assertEqual((path[0], path[-1]), (START, GOAL))
        self.assertEqual(len(path) - 1, 10)
        self.assertTrue(all(z == 2 for x, y, z in path if x == 3))
        self.assertEqual((expanded[0], expanded[-1]), (START, GOAL))
        for x, y, z in path:
            self.assertTrue(0 <= z < 3 and 0 <= y < 3 and 0 <= x < 7)
            self.assertNotEqual(EXAMPLE_GRID[z][y][x], "#")
        for before, after in zip(path, path[1:]):
            self.assertEqual(sum(abs(a - b) for a, b in zip(before, after)), 1)

    def test_start_is_goal(self):
        self.assertEqual(search(EXAMPLE_GRID, START, START), ([START], [START]))

    def test_full_height_wall_blocks_goal(self):
        blocked = (EXAMPLE_GRID[0],) * 3
        path, expanded = search(blocked, START, GOAL)

        self.assertIsNone(path)
        self.assertEqual(len(set(expanded)), 27)
        self.assertTrue(all(0 <= x < 3 for x, y, z in expanded))
