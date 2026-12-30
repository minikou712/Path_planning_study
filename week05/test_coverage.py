"""第 5 周回归：分母、扫描和转场分离、三维净空与整条航线能耗。"""

from dataclasses import replace
from math import dist
import unittest
from unittest.mock import patch

from planners import CoverageConfig, build_capg_coverage, build_zigzag_coverage, compare_coverage
from week04.energy_model import path_energy
from week04.mountain_pv_scene import build_scene
from week05.compare_coverage import build_report
from week05.contours import _marching_square_segments
from week05.coverage import CoverageGrid, _evaluate


class CoverageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = build_scene(seed=42)
        cls.cfg = CoverageConfig()
        cls.capg, cls.zigzag = compare_coverage(cls.scene, cls.cfg)

    def test_closed_flights_clear_every_segment(self):
        for result in (self.capg, self.zigzag):
            self.assertTrue(result.safe)
            self.assertEqual(result.waypoints[0], self.scene.depot)
            self.assertEqual(result.waypoints[-1], self.scene.depot)
            self.assertAlmostEqual(result.total_climb_m, result.total_descent_m)
            self.assertAlmostEqual(result.total_length_m, result.sweep_length_m + result.transition_length_m)
            points = result.waypoints
            for i, (start, end) in enumerate(zip(points, points[1:])):
                clearance = 0 if i in (0, len(points) - 2) else self.cfg.route_clearance_m
                self.assertTrue(self.scene.is_segment_safe(start, end, clearance, 0.25, 3, 3), (start, end))

    def test_level_primitives_and_draped_sweeps(self):
        self.assertEqual(self.capg.sweep_climb_m, 0)
        for line in self.capg.sweeps:
            self.assertEqual(len({p[2] for p in line}), 1)
            self.assertAlmostEqual((line[0][2] - self.cfg.altitude_m) % self.cfg.altitude_quantum_m, 0)
            self.assertGreater(len(line), 1)
            self.assertLessEqual(sum(dist(a, b) for a, b in zip(line, line[1:])), 800)
        self.assertGreater(self.zigzag.sweep_climb_m, 0)
        for line in self.zigzag.sweeps:
            for point in line:
                self.assertAlmostEqual(self.scene.terrain_clearance(point), self.cfg.altitude_m)
                self.assertAlmostEqual(point[1], line[0][1])

    def test_common_denominator_and_sweep_only_coverage(self):
        grid = CoverageGrid(self.scene, self.cfg)
        for result in (self.capg, self.zigzag):
            exposed = grid.covered(result.sweeps)
            self.assertEqual(result.target_cells, len(grid.target))
            self.assertEqual(result.covered_cells, len(exposed))
            self.assertTrue(self.cfg.target_coverage <= result.coverage_ratio <= 1.0)
        self.assertFalse(grid.covered([]))
        # 构造远离起降点的单条短航带，保证起降垂线上方的足迹与扫描区分离。
        sweep = ((350, 380, 75), (354, 380, 75))
        short = _evaluate(grid, 'short', (sweep,), 'fixed')
        self.assertTrue(grid.covered(short.transfers) - grid.covered(short.sweeps))
        self.assertEqual(short.covered_cells, len(grid.covered([sweep])))

    def test_footprint_uses_height_and_rectangular_corners(self):
        grid = CoverageGrid(self.scene, self.cfg)
        z = self.scene.eval_terrain_z(20, 20)
        far = {grid.center(i) for i in grid.footprint((20, 20, z + 30))}
        near = {grid.center(i) for i in grid.footprint((20, 20, z + 15))}
        self.assertIn((31.5, 36.5), far)
        self.assertNotIn((31.5, 36.5), near)
        self.assertNotIn((32.5, 20.5), far)

    def test_report_reconciles_energy_and_climb(self):
        report = build_report(self.scene, self.cfg, [self.capg, self.zigzag])
        for result in (self.capg, self.zigzag):
            row = report['results'][result.method]
            self.assertAlmostEqual(sum(row['energy_components_wh'].values()), row['energy_wh'])
            self.assertAlmostEqual(row['sweep_climb_m'] + row['transition_climb_m'], row['total_climb_m'])
            self.assertTrue(row['meets_coverage_target'])
            self.assertGreater(row['energy_wh'], 0)
            self.assertAlmostEqual(row['wh_per_covered_ha'] * row['covered_area_ha'], row['energy_wh'])

    def test_flat_dem_and_failed_transfer_are_explicit(self):
        flat = build_scene(s_x=0, s_y=0, n_hills=0, n_faults=0)
        with self.assertRaisesRegex(ValueError, '等高线'):
            build_capg_coverage(flat)
        with patch('week05.coverage.plan_safe_route', return_value=None):
            with self.assertRaisesRegex(ValueError, '无法安全转场'):
                build_zigzag_coverage(self.scene)

    def test_saddle_resolves_both_diagonals(self):
        scene = build_scene(width=4, height=4, n_faults=0, n_hills=0)
        for sign in (-1, 1):
            lines = _marching_square_segments(scene, [[2 * sign, -sign], [-sign, 2 * sign]], 0)
            self.assertEqual(len(lines), 2)
            self.assertEqual(lines[0][0][1], 0)
            self.assertEqual(lines[0][1][0], 4)

    def test_continuous_energy_is_invariant_to_straight_line_subdivision(self):
        start, end = (0, 0, 0), (10, 0, 1)
        direct = path_energy([start, end], continuous=True)
        split = path_energy([start, (1, 0, 0.1), (1, 0, 0.1), end], continuous=True)
        self.assertAlmostEqual(split.total_wh, direct.total_wh)
        self.assertEqual(split.turn_count, 0)
        corner = path_energy([start, (1, 0, 0), (1, 0, 1), (1, 1, 1)], continuous=True)
        self.assertEqual(corner.turn_count, 1)
        self.assertAlmostEqual(corner.turn_wh, 600 * 2 / 3600)

    def test_invalid_camera_and_sampling(self):
        for changes in [dict(side_overlap=True), dict(altitude_m=0), dict(vfov_deg=180),
                        dict(coverage_grid_step_m=0), dict(target_coverage=1.1),
                        dict(contour_level_spacing_m=float('nan')), dict(route_clearance_m=-1)]:
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                replace(self.cfg, **changes)
