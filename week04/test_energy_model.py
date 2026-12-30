import unittest

from week04.energy_model import (
    EnergyModelConfig,
    battery_budget_wh,
    path_energy,
    segment_energy,
    turn_energy,
)


class EnergyModelTests(unittest.TestCase):
    def test_horizontal_segment_reports_four_component_energy(self):
        result = segment_energy((0.0, 0.0, 0.0), (10.0, 0.0, 0.0))

        self.assertAlmostEqual(result.distance_m, 10.0)
        self.assertAlmostEqual(result.duration_s, 2.0)
        self.assertGreater(result.hover_wh, 0.0)
        self.assertGreater(result.horizontal_drag_wh, 0.0)
        self.assertEqual(result.vertical_wh, 0.0)
        self.assertGreater(result.acceleration_wh, 0.0)
        self.assertAlmostEqual(
            result.total_wh,
            result.hover_wh
            + result.horizontal_drag_wh
            + result.vertical_wh
            + result.acceleration_wh
            + result.clamp_wh,
        )

    def test_climb_costs_more_than_descent_for_same_segment(self):
        climb = segment_energy((0.0, 0.0, 0.0), (20.0, 0.0, 10.0))
        descent = segment_energy((0.0, 0.0, 10.0), (20.0, 0.0, 0.0))

        self.assertGreater(climb.total_wh, descent.total_wh)
        self.assertGreater(climb.vertical_wh, 0.0)
        self.assertLess(descent.vertical_wh, 0.0)

    def test_power_floor_is_accounted_for(self):
        config = EnergyModelConfig(
            hover_power_w=100.0,
            horizontal_coeff_w_s2_per_m2=0.0,
            min_power_w=300.0,
            horizontal_speed_mps=1.0,
        )
        result = segment_energy((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), config)

        self.assertAlmostEqual(result.duration_s, 1.0)
        self.assertGreater(result.clamp_wh, 0.0)
        self.assertAlmostEqual(result.hover_wh + result.clamp_wh, 300.0 / 3600.0)

    def test_turn_energy_uses_angle_and_rate(self):
        config = EnergyModelConfig(turn_power_w=720.0, turn_rate_deg_per_s=90.0)

        self.assertAlmostEqual(turn_energy(90.0, config), 720.0 / 3600.0)
        self.assertAlmostEqual(turn_energy(-90.0, config), 720.0 / 3600.0)
        self.assertEqual(turn_energy(0.0, config), 0.0)

    def test_closed_path_adds_return_segment_and_turns(self):
        result = path_energy(
            ((0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 10.0, 0.0)),
            closed=True,
        )

        self.assertEqual(len(result.segments), 3)
        self.assertEqual(result.turn_count, 3)
        self.assertGreater(result.turn_wh, 0.0)
        self.assertAlmostEqual(
            result.total_wh,
            sum(segment.total_wh for segment in result.segments) + result.turn_wh,
        )

    def test_battery_budget_defaults_to_seventy_percent(self):
        config = EnergyModelConfig(battery_wh=548.0, usable_battery_fraction=0.7)

        self.assertAlmostEqual(battery_budget_wh(config), 383.6)

    def test_invalid_parameters_are_rejected(self):
        with self.assertRaises(ValueError):
            EnergyModelConfig(horizontal_speed_mps=0.0)
        with self.assertRaises(ValueError):
            segment_energy((0.0, 0.0, 0.0), (float("nan"), 0.0, 0.0))
        with self.assertRaises(ValueError):
            path_energy(())


if __name__ == "__main__":
    unittest.main()
