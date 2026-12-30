import unittest

try:
    import ortools  # noqa: F401
except ImportError:
    ortools = None

from week04.mission import (
    MissionConfig,
    build_energy_matrix,
    build_inspection_mission,
    solve_sorties,
    verify_sortie_result,
    verify_mission_edges,
)
from week04.mountain_pv_scene import build_scene


class MissionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = build_scene(seed=42, n_faults=60)
        cls.mission = build_inspection_mission(cls.scene)

    def test_mission_contains_depot_and_all_inspection_points(self):
        self.assertEqual(self.mission.node_count, 61)
        self.assertEqual(self.mission.points[0], self.scene.depot)
        self.assertEqual(
            self.mission.points[1:],
            tuple(fault.p_inspect for fault in self.scene.faults),
        )

    def test_energy_matrix_is_square_and_fully_feasible(self):
        matrix = build_energy_matrix(self.mission)

        self.assertEqual(len(matrix), 61)
        self.assertTrue(all(len(row) == 61 for row in matrix))
        self.assertTrue(all(matrix[i][i] == float("inf") for i in range(61)))
        self.assertTrue(all(matrix[i][j] < float("inf") for i in range(61) for j in range(61) if i != j))

    def test_mountain_edges_are_directional(self):
        matrix = self.mission.cost_matrix_wh
        differences = [
            abs(matrix[i][j] - matrix[j][i])
            for i in range(61)
            for j in range(i + 1, 61)
        ]

        self.assertGreater(max(differences), 1e-6)

    def test_all_routes_pass_independent_safety_verification(self):
        self.assertEqual(verify_mission_edges(self.mission), (True, "all mission edges are feasible and safe"))

    def test_detour_has_high_altitude_and_no_fly_zone_avoidance(self):
        detours = [
            route
            for row in self.mission.routes
            for route in row
            if not route.direct and route.feasible
        ]

        self.assertTrue(detours)
        self.assertTrue(any(max(point[2] for point in route.waypoints) > self.scene.airspace_top for route in detours))

    def test_invalid_mission_config_is_rejected(self):
        with self.assertRaises(ValueError):
            MissionConfig(sample_step_m=0.0)
        with self.assertRaises(ValueError):
            MissionConfig(nfz_margin_m=-1.0)

    @unittest.skipUnless(ortools is not None, "requires OR-Tools")
    def test_sorties_respect_the_seventy_percent_battery_budget(self):
        result = solve_sorties(self.mission, time_limit_s=1.0)

        self.assertTrue(result.feasible, result.reason)
        self.assertLessEqual(result.max_sortie_cost, self.mission.sortie_budget_wh)
        self.assertEqual(
            verify_sortie_result(self.mission, result),
            (True, "all sorties are closed, covered, energy-bounded, and safe"),
        )


if __name__ == "__main__":
    unittest.main()
