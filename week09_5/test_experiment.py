"""不依赖外部地理文件的最小压力场景回归。"""

import unittest

from affine import Affine
import numpy as np

from week04.mountain_pv_scene import Box
from week07.terrain import Terrain
from week09_5.flight import Coverage, closed_stats, decide, inspect
from week09_5.planning import detour, plan
from week09_5.returns import evaluate, fixed, spatial_return, terrain_return
from week09_5.scene import Case, Node, World


def flat():
    dem = Terrain(np.zeros((11, 11)), Affine.identity(), 4326)
    return World(dem, dict(width_m=100., height_m=100.), 0., 3.)


class CollisionTests(unittest.TestCase):
    def setUp(self):
        self.world = flat()
        self.a, self.b = (40., 50., 50.), (60., 50., 50.)
        self.world.capsule('wire', (50., 40., 50.), (50., 60., 50.), .1)

    def test_thin_wire_between_waypoints_and_exact_buffer(self):
        self.assertTrue(self.world.clear(self.a, self.a))
        self.assertTrue(self.world.clear(self.b, self.b))
        self.assertFalse(self.world.clear(self.a, self.b))
        self.assertFalse(self.world.clear((40., 50., 53.1), (60., 50., 53.1)))
        self.assertTrue(self.world.clear((40., 50., 53.11), (60., 50., 53.11)))

    def test_all_detours_check_the_whole_edge(self):
        for method in ('vertical', 'horizontal', 'astar', 'theta', 'rrt'):
            with self.subTest(method=method):
                path = detour(self.world, self.a, self.b, method, 42)
                self.assertIsNotNone(path)
                self.assertEqual((path[0], path[-1]), (self.a, self.b))
                self.assertTrue(inspect(self.world, path)['valid'])
                self.assertGreater(len(path), 2)

    def test_no_shortcut_across_nodata_or_height_bounds(self):
        world = flat()
        world.terrain.z[5, 5] = np.nan
        self.assertFalse(world.clear(self.a, self.b))
        self.assertFalse(inspect(world, [self.a, self.b])['valid'])
        self.assertFalse(world.clear(self.a, (40., 50., 121.)))
        self.assertFalse(world.clear(self.a, (40., -1., 50.)))

    def test_vertical_landing_collision(self):
        self.world.boxes.append(Box('roof', 38., 42., 48., 52., 0., 16.))
        self.assertTrue(self.world.clear(self.a, self.a))
        audit = inspect(self.world, [self.a], takeoff=True)
        self.assertEqual(audit['conflicts'], 2)
        self.assertFalse(audit['valid'])
        self.assertEqual(audit['objects'], 'roof')

    def test_blocked_exposure_is_not_transferred_to_detour(self):
        nodes = [Node(self.a, 0), Node((50., 50., 50.), 1, True), Node(self.b, 2)]
        case = Case('wire', dict(direct_index=2), {}, nodes, 42)
        route, dropped, _ = plan(self.world, case, 'theta')
        self.assertEqual(dropped, [1])
        self.assertEqual(Coverage(self.world, nodes).retained(route), 0.)
        path, stats = closed_stats(route, 0.)
        self.assertEqual(stats['photos'], 0)
        self.assertTrue(inspect(self.world, path, takeoff=True)['valid'])
        case.record['direct_index'] = 1
        self.assertEqual(plan(self.world, case, 'theta')[2], 'fixed_blocked')


class ReturnTests(unittest.TestCase):
    def test_ridge_above_ceiling_requires_lateral_offset(self):
        world = flat()
        world.terrain.z[5, 5] = 135.
        start, home = (90., 50., 50.), (10., 50., 50.)
        self.assertEqual(inspect(world, fixed(world, start, home))['minimum_m'], -15.)
        self.assertIsNone(terrain_return(world, start, home))
        path = spatial_return(world, start, home)
        self.assertTrue(inspect(world, path)['valid'])
        self.assertTrue(any(p[1] != 50. for p in path))

    def test_no_return_if_landing_blocked(self):
        world = flat()
        world.capsule('wire', (0., 50., 10.), (20., 50., 10.), .1)
        rows, checks, _ = evaluate(world, [Node((10., 50., 50.), 0)])
        self.assertTrue(all(not row['valid'] for row in rows))
        self.assertEqual(decide(checks, 100), ('no_launch', None))

    def test_budget_and_energy_selection(self):
        world = flat()
        nodes = [Node((i + 1., 50., 50.), i) for i in range(51)]
        results, checks, _ = evaluate(world, nodes)
        last = {r['strategy']: r for r in results[-4:]}
        self.assertEqual(last['retrace']['status'], 'over_limit')
        self.assertEqual(last['retrace']['total_points'], 101)
        self.assertEqual(last['spatial']['total_points'], 52)
        self.assertAlmostEqual(checks[-1]['return_wh'], last['spatial']['energy_wh'])
        self.assertGreater(checks[-1]['trigger_pct'], 20.)
        self.assertEqual(decide(checks, 100), ('complete', 50))

    def test_stops_before_first_infeasible_next_point(self):
        checks = [dict(required_start_pct=x) for x in [24., 36., 30.]]
        self.assertEqual(decide(checks, 23.), ('no_launch', None))
        self.assertEqual(decide(checks, 35.), ('early_return', 0))
        self.assertEqual(decide(checks, 36.), ('complete', 2))
        checks[1]['required_start_pct'] = None
        self.assertEqual(decide(checks, 100.), ('no_return_next', 0))


if __name__ == '__main__':
    unittest.main()
