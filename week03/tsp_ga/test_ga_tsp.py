import unittest

from week03.tsp_ga.ga_tsp import (
    build_euclidean_matrix,
    generate_pv_fault_points,
    order_crossover,
    solve_tsp_ga,
    solve_tsp_nn_2opt,
    tour_length,
    two_opt_improve,
)


class GATSPTests(unittest.TestCase):
    def test_order_crossover_preserves_valid_permutation(self):
        import random

        rng = random.Random(7)
        p1 = list(range(1, 30))
        p2 = list(range(29, 0, -1))
        for _ in range(30):
            child = order_crossover(p1, p2, rng)
            self.assertEqual(len(child), 29)
            self.assertEqual(set(child), set(range(1, 30)))

    def test_two_opt_untangles_crossed_square(self):
        # Square corners in crossed bowtie order: (0,0)->(10,10)->(10,0)->(0,10)->(0,0)
        pts = [(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)]
        mat = build_euclidean_matrix(pts)
        crossed = [0, 1, 2, 3, 0]
        improved = two_opt_improve(crossed, mat)
        self.assertEqual(improved[0], 0)
        self.assertEqual(improved[-1], 0)
        self.assertEqual(set(improved[:-1]), {0, 1, 2, 3})
        self.assertAlmostEqual(tour_length(improved, mat), 40.0, places=9)

    def test_ga_solves_30_point_tsp_deterministically_and_converges(self):
        pts = generate_pv_fault_points(n=30, seed=42)
        self.assertEqual(len(pts), 30)

        res1 = solve_tsp_ga(pts, pop_size=100, generations=250, seed=42)
        res2 = solve_tsp_ga(pts, pop_size=100, generations=250, seed=42)

        self.assertEqual(res1.tour, res2.tour)
        self.assertAlmostEqual(res1.length_m, res2.length_m, places=9)
        self.assertEqual(res1.tour[0], 0)
        self.assertEqual(res1.tour[-1], 0)
        self.assertEqual(len(res1.tour), 31)
        self.assertEqual(set(res1.tour[:-1]), set(range(30)))

        # Best history must be monotonically non-increasing and strictly improve from gen 0.
        for prev, curr in zip(res1.best_history, res1.best_history[1:]):
            self.assertLessEqual(curr, prev + 1e-9)
        self.assertLess(res1.best_history[-1], res1.best_history[0])

    def test_ga_with_2opt_and_nn_2opt_produce_high_quality_30pt_tours(self):
        pts = generate_pv_fault_points(n=30, seed=42)
        nn2 = solve_tsp_nn_2opt(pts)
        ga_mem = solve_tsp_ga(
            pts, pop_size=90, generations=220, seed=42, local_search_2opt=True
        )
        self.assertEqual(set(nn2.tour[:-1]), set(range(30)))
        self.assertEqual(set(ga_mem.tour[:-1]), set(range(30)))
        self.assertLessEqual(ga_mem.length_m, nn2.length_m * 1.05)

    def test_two_opt_never_worsens_asymmetric_cost_matrix(self):
        # Symmetric 2-opt delta sees 0->2 (5) + 1->3 (5) < 0->1 (10) + 2->3 (10),
        # ignoring that reversing inner edge 1->2 (1) to 2->1 (200) blows total cost from 22 to 211.
        asym = (
            (0.0, 10.0, 5.0, 100.0),
            (100.0, 0.0, 1.0, 5.0),
            (100.0, 200.0, 0.0, 10.0),
            (1.0, 100.0, 100.0, 0.0),
        )
        tour = [0, 1, 2, 3, 0]
        before = tour_length(tour, asym)
        after_tour = two_opt_improve(tour, asym)
        self.assertLessEqual(tour_length(after_tour, asym), before + 1e-9)
