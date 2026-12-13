import importlib.util
import unittest

from week03.vrp_ortools.multi_sortie_vrp import (
    generate_100pt_instance,
    generate_asymmetric_slope_instance,
    route_cost,
    solve_multi_sortie_vrp,
    verify_vrp_solution,
)


ORTOOLS_AVAILABLE = importlib.util.find_spec("ortools") is not None


class MultiSortieVRPTests(unittest.TestCase):
    def test_generators_produce_valid_symmetric_and_asymmetric_matrices(self):
        pts, mat = generate_100pt_instance(seed=42)
        self.assertEqual(len(pts), 100)
        self.assertEqual(len(mat), 100)
        self.assertAlmostEqual(mat[1][5], mat[5][1], places=9)

        slope_pts, sym_mat, asym_mat = generate_asymmetric_slope_instance()
        self.assertEqual(len(slope_pts), 12)
        # Asymmetric slope matrix must strictly differ between uphill and downhill directions.
        diffs = [
            abs(asym_mat[i][j] - asym_mat[j][i])
            for i in range(len(slope_pts))
            for j in range(len(slope_pts))
            if i != j
        ]
        self.assertGreater(max(diffs), 10.0)
        self.assertEqual(len(sym_mat), 12)

    @unittest.skipUnless(ORTOOLS_AVAILABLE, "ortools not installed in this Python interpreter")
    def test_100_point_multi_sortie_vrp_satisfies_all_constraints(self):
        _, mat = generate_100pt_instance(seed=42)
        res = solve_multi_sortie_vrp(
            mat,
            depot=0,
            max_sortie_cost=900.0,
            time_limit_s=3.0,
        )
        self.assertTrue(res.feasible, msg=res.reason)
        self.assertGreaterEqual(len(res.sorties), 2)
        ok, err = verify_vrp_solution(res, mat, depot=0, max_sortie_cost=900.0)
        self.assertTrue(ok, msg=err)

    @unittest.skipUnless(ORTOOLS_AVAILABLE, "ortools not installed in this Python interpreter")
    def test_asymmetric_slope_vrp_prefers_gentle_climb_direction_over_reverse(self):
        _, sym_mat, asym_mat = generate_asymmetric_slope_instance()
        asym_res = solve_multi_sortie_vrp(
            asym_mat,
            depot=0,
            max_sortie_cost=2500.0,
            max_vehicles=1,
            time_limit_s=2.0,
        )
        self.assertTrue(asym_res.feasible, msg=asym_res.reason)
        self.assertEqual(len(asym_res.sorties), 1)

        tour = asym_res.sorties[0].nodes
        fwd_cost = route_cost(tour, asym_mat)
        rev_cost = route_cost(tuple(reversed(tour)), asym_mat)
        self.assertLess(fwd_cost, rev_cost)

        # Asymmetric solver should also beat the pure 2D Euclidean tour evaluated on slope energy.
        sym_res = solve_multi_sortie_vrp(
            sym_mat,
            depot=0,
            max_sortie_cost=2500.0,
            max_vehicles=1,
            time_limit_s=2.0,
        )
        self.assertTrue(sym_res.feasible)
        sym_tour = sym_res.sorties[0].nodes
        sym_energy_fwd = route_cost(sym_tour, asym_mat)
        sym_energy_rev = route_cost(tuple(reversed(sym_tour)), asym_mat)
        self.assertLessEqual(fwd_cost, min(sym_energy_fwd, sym_energy_rev) + 1e-6)

    @unittest.skipUnless(ORTOOLS_AVAILABLE, "ortools not installed in this Python interpreter")
    def test_infeasible_vrp_instances_report_reason_cleanly(self):
        _, mat = generate_100pt_instance(seed=42)
        # Case 1: max_sortie_cost too small for farthest node round-trip.
        too_short = solve_multi_sortie_vrp(mat, depot=0, max_sortie_cost=200.0, time_limit_s=1.0)
        self.assertFalse(too_short.feasible)
        self.assertIn("round-trip", too_short.reason.lower())

        # Case 2: max_vehicles=1 cannot fit a 100-point field within 900 m.
        too_few_vehicles = solve_multi_sortie_vrp(
            mat, depot=0, max_sortie_cost=900.0, max_vehicles=1, time_limit_s=1.0
        )
        self.assertFalse(too_few_vehicles.feasible)
        self.assertTrue(len(too_few_vehicles.reason) > 0)

    @unittest.skipUnless(ORTOOLS_AVAILABLE, "ortools not installed in this Python interpreter")
    def test_default_max_vehicles_handles_many_short_sorties_without_spurious_failure(self):
        import math

        # 19 targets on a ring of radius 250 m around depot (0, 0); adjacent spacing ~82.3 m.
        # With max_sortie_cost=520 m, each sortie can visit only 1 target (500 m round-trip),
        # requiring 19 sorties (> (20-1)//2 = 9 and > 16).
        pts = [(0.0, 0.0)] + [
            (250.0 * math.cos(2.0 * math.pi * k / 19), 250.0 * math.sin(2.0 * math.pi * k / 19))
            for k in range(19)
        ]
        mat = [[math.dist(a, b) for b in pts] for a in pts]
        res = solve_multi_sortie_vrp(mat, depot=0, max_sortie_cost=520.0, time_limit_s=2.0)
        self.assertTrue(res.feasible, msg=res.reason)
        self.assertEqual(len(res.sorties), 19)
        ok, err = verify_vrp_solution(res, mat, depot=0, max_sortie_cost=520.0)
        self.assertTrue(ok, msg=err)
