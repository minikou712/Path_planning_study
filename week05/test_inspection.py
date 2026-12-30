from dataclasses import replace
import unittest

from week04.mountain_pv_scene import build_scene
from week05.compare_inspection import compare_inspection


class InspectionTests(unittest.TestCase):
    def test_each_flight_includes_endpoint_turns(self):
        report = compare_inspection(build_scene(n_faults=4))
        for objective in ('distance_m', 'total_wh'):
            result = report[objective]
            self.assertEqual(sorted(result['tour'][1:-1]), [1, 2, 3, 4])
            self.assertEqual(result['tour'][0], 0)
            self.assertEqual(result['tour'][-1], 0)
            legs = result['legs']
            self.assertEqual(len(legs), 5)
            self.assertAlmostEqual(sum(leg['distance_m'] for leg in legs), result['distance_m'])
            self.assertAlmostEqual(sum(leg['energy_wh'] for leg in legs) + result['junction_turn_wh'],
                                   result['energy_wh'])

    def test_unreachable_inspection_is_reported_before_ga(self):
        scene = build_scene(n_faults=1)
        scene.faults[0] = replace(scene.faults[0], p_inspect=(170, 240, 200))
        report = compare_inspection(scene)
        self.assertEqual(report['unreachable_pairs'], [[0, 1], [1, 0]])
        self.assertNotIn('total_wh', report)
