import math
import random
import unittest

from week03.tsp_ga.ga_tsp import (
    build_euclidean_matrix,
    compute_gap_percent,
    generate_pv_fault_points,
    inversion_mutation,
    order_crossover,
    solve_tsp_ga,
    solve_tsp_multistart_2opt,
    solve_tsp_nn_2opt,
    swap_mutation,
    tour_fitness,
    tour_length,
    two_opt_improve,
    verify_tsp_tour,
)


class GATSPTests(unittest.TestCase):
    def test_order_crossover_preserves_valid_permutation(self):
        rng = random.Random(7)
        p1 = list(range(1, 30))
        p2 = list(range(29, 0, -1))
        for _ in range(30):
            child = order_crossover(p1, p2, rng)
            self.assertEqual(len(child), 29)
            self.assertEqual(set(child), set(range(1, 30)))

    def test_order_crossover_matches_chapter7_worked_example(self):
        # 对照笔记 7.2 的 8 点手算示例：
        # Parent1 = [1, 2, 3, 4, 5, 6, 7, 8], 切出片段 [3, 4, 5, 6]（下标 2..5）
        # Parent2 = [4, 7, 2, 8, 5, 1, 6, 3], 从 cut2+1=6 开始环形扫描: 6, 3, 4, 7, 2, 8, 5, 1
        # 剔除 {3,4,5,6} 剩余 [7, 2, 8, 1]，从位置 6 环形填入 -> [8, 1, 3, 4, 5, 6, 7, 2]
        class _FixedCutRng(random.Random):
            def sample(self, population, k, *, counts=None):
                return [2, 5]

        p1 = [1, 2, 3, 4, 5, 6, 7, 8]
        p2 = [4, 7, 2, 8, 5, 1, 6, 3]
        child = order_crossover(p1, p2, _FixedCutRng())
        self.assertEqual(child, [8, 1, 3, 4, 5, 6, 7, 2])

    def test_mutation_operators_and_fitness_and_gap_helpers(self):
        rng = random.Random(123)
        base = list(range(1, 15))
        inv = inversion_mutation(base, rng)
        swp = swap_mutation(base, rng)
        self.assertEqual(set(inv), set(base))
        self.assertEqual(set(swp), set(base))
        self.assertNotEqual(inv, base)
        self.assertNotEqual(swp, base)
        # 不修改调用方原始列表
        self.assertEqual(base, list(range(1, 15)))

        self.assertAlmostEqual(tour_fitness(200.0), 0.005, places=12)
        self.assertAlmostEqual(compute_gap_percent(1050.0, 1000.0), 5.0, places=9)
        with self.assertRaises(ValueError):
            tour_fitness(0.0)
        with self.assertRaises(ValueError):
            compute_gap_percent(100.0, 0.0)

    def test_verify_tsp_tour_catches_invalid_routes(self):
        ok, msg = verify_tsp_tour((0, 2, 1, 3, 0), n_points=4, depot=0)
        self.assertTrue(ok, msg=msg)

        # 未闭合
        ok_open, _ = verify_tsp_tour((0, 2, 1, 3), n_points=4, depot=0)
        self.assertFalse(ok_open)
        # 重复访问节点 1、遗漏节点 3
        ok_dup, _ = verify_tsp_tour((0, 1, 2, 1, 0), n_points=4, depot=0)
        self.assertFalse(ok_dup)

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
        ok, msg = verify_tsp_tour(res1.tour, n_points=30, depot=0)
        self.assertTrue(ok, msg=msg)

        # Best history must be monotonically non-increasing and strictly improve from gen 0.
        for prev, curr in zip(res1.best_history, res1.best_history[1:]):
            self.assertLessEqual(curr, prev + 1e-9)
        self.assertLess(res1.best_history[-1], res1.best_history[0])

    def test_ga_mutation_modes_and_multistart_2opt_reference(self):
        pts = generate_pv_fault_points(n=30, seed=42)
        nn2 = solve_tsp_nn_2opt(pts)
        ms2 = solve_tsp_multistart_2opt(pts, restarts=15, seed=42)
        ga_inv = solve_tsp_ga(
            pts, pop_size=90, generations=220, seed=42, mutation_mode="inversion"
        )
        ga_swp = solve_tsp_ga(
            pts, pop_size=90, generations=220, seed=42, mutation_mode="swap"
        )
        ga_mem = solve_tsp_ga(
            pts, pop_size=90, generations=220, seed=42, local_search_2opt=True
        )
        for res in (nn2, ms2, ga_inv, ga_swp, ga_mem):
            ok, msg = verify_tsp_tour(res.tour, n_points=30, depot=0)
            self.assertTrue(ok, msg=msg)
        # Multi-start 2-opt includes NN start, so it must be at least as good as NN+2-opt.
        self.assertLessEqual(ms2.length_m, nn2.length_m + 1e-9)
        # Memetic GA+2-opt should stay within 5% of multi-start 2-opt reference.
        self.assertLessEqual(compute_gap_percent(ga_mem.length_m, ms2.length_m), 5.0)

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

    def test_validation_rejects_invalid_ga_parameters_and_bad_matrices(self):
        pts = generate_pv_fault_points(n=6, seed=1)
        with self.assertRaises(ValueError):
            solve_tsp_ga(pts, crossover_rate=math.nan)
        with self.assertRaises(ValueError):
            solve_tsp_ga(pts, mutation_rate=1.5)
        with self.assertRaises(ValueError):
            solve_tsp_ga(pts, mutation_mode="unknown")
        with self.assertRaises(ValueError):
            solve_tsp_ga(pts, elite_size=0)
        with self.assertRaises(ValueError):
            solve_tsp_ga(pts, tournament_k=True)  # type: ignore[arg-type]
        bad_mat = (
            (0.0, 1.0, 2.0),
            (1.0, 0.0, -5.0),
            (2.0, 5.0, 0.0),
        )
        with self.assertRaises(ValueError):
            solve_tsp_ga(bad_mat)
        nan_mat = (
            (0.0, math.nan, 2.0),
            (1.0, 0.0, 5.0),
            (2.0, 5.0, 0.0),
        )
        with self.assertRaises(ValueError):
            solve_tsp_nn_2opt(nan_mat)
        # 2-point axis coordinates vs 2x2 matrix disambiguation & ragged input
        two_pts_res = solve_tsp_nn_2opt([(0.0, 0.0), (10.0, 0.0)])
        self.assertAlmostEqual(two_pts_res.length_m, 20.0, places=9)
        two_pts_neg = solve_tsp_nn_2opt([(0.0, 0.0), (-10.0, 0.0)])
        self.assertAlmostEqual(two_pts_neg.length_m, 20.0, places=9)
        two_mat_res = solve_tsp_nn_2opt(((0.0, 7.0), (9.0, 0.0)))
        self.assertAlmostEqual(two_mat_res.length_m, 16.0, places=9)
        with self.assertRaises(ValueError):
            solve_tsp_nn_2opt([(0.0, 0.0), (10.0,)])  # type: ignore[arg-type]
        with self.assertRaises(ValueError):
            generate_pv_fault_points(n=5, depot=(math.nan, 0.0))
        # Asymmetric N=3 must allow reversing the 3-node loop 0->1->2->0 to 0->2->1->0
        asym3 = ((0.0, 1.0, 2.0), (2.0, 0.0, 1.0), (100.0, 2.0, 0.0))
        res3 = solve_tsp_nn_2opt(asym3)
        self.assertEqual(res3.tour, (0, 2, 1, 0))
        self.assertAlmostEqual(res3.length_m, 6.0, places=9)
        # verify_tsp_tour rejects bool / float node indices
        self.assertFalse(verify_tsp_tour((False, True, 2, False), n_points=3, depot=0)[0])
        self.assertFalse(verify_tsp_tour((0, 1.0, 2.0, 0), n_points=3, depot=0)[0])  # type: ignore[arg-type]
