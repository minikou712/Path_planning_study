"""第 6 周消融变量隔离、达标条件与有向代价回归。"""

import unittest
from dataclasses import replace
from unittest.mock import patch

from week04.energy_model import turn_energy
from week04.mountain_pv_scene import build_scene
from week05.compare_inspection import prepare_inspection
from week05.coverage import CoverageConfig, _order_contours, build_capg_coverage
from week06.benchmark import coverage_trial, weighted_matrix


class BenchmarkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = build_scene(seed=42, n_faults=3)
        cls.cfg = CoverageConfig(coverage_grid_step_m=4)
        # 在起降点附近放两条定高基元，第一条的末端靠近起降点。
        cls.lines = [((36, 20, 45), (24, 20, 45)), ((36, 32, 45), (24, 32, 45))]

    def test_greedy_selects_each_line_once_and_draping_preserves_xy(self):
        with patch('week05.coverage._grow_primitives', return_value=self.lines):
            fixed = build_capg_coverage(self.scene, self.cfg, greedy=True)
            draped = build_capg_coverage(self.scene, self.cfg, greedy=True, quantize=False)
        self.assertEqual(fixed.routing, 'greedy energy')
        self.assertEqual(fixed.sweeps, (self.lines[0][::-1], self.lines[1]))
        expected = sorted(p[:2] for line in self.lines for p in line)
        self.assertEqual(sorted(p[:2] for line in draped.sweeps for p in line), expected)
        for line in draped.sweeps:
            for point in line:
                self.assertAlmostEqual(self.scene.terrain_clearance(point), self.cfg.altitude_m)

    def test_turn_ablation_only_changes_ordering_cost(self):
        with patch('week05.coverage._grow_primitives', return_value=self.lines), \
                patch('week05.coverage._order_contours', wraps=_order_contours) as order:
            result = build_capg_coverage(self.scene, self.cfg, price_turns=False)
        self.assertEqual(order.call_args.args[3].energy.turn_power_w, 0)
        self.assertGreater(result.energy.total_turn_deg, 0)
        self.assertAlmostEqual(result.energy.turn_wh, turn_energy(result.energy.total_turn_deg, self.cfg.energy))

    def test_failed_planning_is_distinct_from_unmet_targets(self):
        flat = build_scene(s_x=0, s_y=0, n_hills=0, n_faults=0)
        failure = coverage_trial(flat, self.cfg, 'capg', {})
        self.assertFalse(failure['success'])
        self.assertIn('等高线', failure['error'])
        with patch('week05.coverage._grow_primitives', return_value=self.lines):
            row = coverage_trial(self.scene, self.cfg, 'no_atsp', {'greedy': True})
            tiny = replace(self.cfg, target_coverage=0.0001, energy=replace(self.cfg.energy, battery_wh=1))
            limited = coverage_trial(self.scene, tiny, 'no_atsp', {'greedy': True})
        self.assertEqual((row['success'], row['within_budget'], row['meets_target']), (False, True, False))
        self.assertEqual((limited['success'], limited['within_budget'], limited['meets_target']), (False, False, True))

    def test_weight_endpoints_and_mixed_units(self):
        mission = prepare_inspection(self.scene, self.cfg.mission_config)
        distance = weighted_matrix(mission, 0)
        energy = weighted_matrix(mission, 1)
        mixed = weighted_matrix(mission, 0.25)
        level_rate = (600 + 5.5 * 5**2) / (3600 * 5)
        for i, row in enumerate(mission.routes):
            for j, route in enumerate(row):
                if i == j:
                    self.assertEqual((distance[i][j], energy[i][j], mixed[i][j]), (0, 0, 0))
                    continue
                self.assertEqual(distance[i][j], route.energy.distance_m)
                self.assertEqual(energy[i][j], route.cost_wh)
                self.assertAlmostEqual(mixed[i][j], 0.75 * level_rate * distance[i][j] + 0.25 * energy[i][j])
        with self.assertRaises(ValueError):
            weighted_matrix(mission, 1.5)
