"""针对相机轴、曝光点、补扫和方向选择的回归检查。"""

import unittest
from importlib.util import find_spec


@unittest.skipUnless(all(find_spec(m) for m in ('numpy', 'scipy', 'ortools')), '需要第 6.5 周数值环境')
class HuangshanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np
        from week06_5.matched import Surface

        cls.np = np
        cls.surface = Surface(np.zeros((33, 38)), 200., 200.)

    def test_camera_axes_and_actual_agl(self):
        mask = self.surface.mask(self.np.array([[100., 100., 50.]]))
        self.assertEqual(mask.sum(), 28 * 20)
        self.assertTrue(mask[50, 62])
        self.assertFalse(mask[62, 50])
        lower = self.surface.mask(self.np.array([[100., 100., 25.]]))
        self.assertEqual(lower.sum(), mask.sum() // 4)

    def test_transfers_and_return_are_not_exposures(self):
        from week06_5.matched import join_scans

        line = self.np.array([[140., 150., 50.], [150., 150., 50.]])
        path, shots = join_scans(self.surface, [line])
        self.np.testing.assert_array_equal(path[0], path[-1])
        self.np.testing.assert_array_equal(path[shots], line)
        self.assertGreater(self.surface.mask(path).sum(), self.surface.mask(path[shots]).sum())

    def test_rescan_can_meet_99_percent_after_growth_stops(self):
        from week06_5.matched import match_target

        line = self.np.array([[50., 50., 50.], [60., 50., 50.]])
        scans, extra = match_target(self.surface, [line], 99)
        self.assertGreater(extra, 0)
        self.assertGreaterEqual(self.surface.mask(self.np.vstack(scans)).mean(), .99)
        self.assertLess(self.surface.mask(self.np.vstack(scans[:-1])).mean(), .99)

    def test_exactly_one_direction_and_one_mandatory_point(self):
        from week06_5.matched import ordered_indices

        matrix = self.np.array([[0, 20, 1, 8], [6, 0, 2, 3], [4, 5, 0, 1], [1, 2, 2, 0]])
        self.assertEqual(ordered_indices(matrix, [(1, 2)]), [2, 3])

    def test_target_changes_camera_layout(self):
        from week06_5.matched import grid_plan

        class Model:
            @staticmethod
            def calculate_path_energy(path):
                return {'E_total': len(path)}

        for target in (97, 98, 99):
            path, shots = grid_plan(self.surface, target, 'adaptive', Model())
            coverage = self.surface.mask(path[shots]).mean() * 100
            self.assertGreaterEqual(coverage, target)
            self.assertLess(coverage, target + 1)
