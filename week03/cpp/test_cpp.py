import math
import unittest

from week03.cpp.pv_cpp import (
    DEPOT,
    NO_FLY_ZONES,
    PV_POLYGON,
    compute_swath_spacing,
    generate_cpp_path,
    optimize_heading,
    segment_intersects_polygon,
    split_cpp_into_sorties,
)


class PVCPPTests(unittest.TestCase):
    def test_compute_swath_spacing_from_camera_geometry(self):
        # altitude=35m, hfov=48 deg -> footprint = 2 * 35 * tan(24 deg) ~= 31.166 m
        # side_overlap=0.70 -> spacing ~= 9.350 m
        footprint, spacing = compute_swath_spacing(
            altitude_m=35.0, hfov_deg=48.0, side_overlap=0.70
        )
        expected_fp = 2.0 * 35.0 * math.tan(math.radians(24.0))
        self.assertAlmostEqual(footprint, expected_fp, places=6)
        self.assertAlmostEqual(spacing, expected_fp * 0.30, places=6)

        with self.assertRaises(ValueError):
            compute_swath_spacing(altitude_m=0.0, hfov_deg=48.0, side_overlap=0.7)
        with self.assertRaises(ValueError):
            compute_swath_spacing(altitude_m=35.0, hfov_deg=48.0, side_overlap=1.0)

    def test_cpp_path_covers_flyable_area_and_strictly_avoids_no_fly_zones(self):
        plan = generate_cpp_path(
            PV_POLYGON,
            NO_FLY_ZONES,
            swath_spacing=12.0,
            heading_deg=25.0,
            buffer_m=2.0,
        )
        self.assertGreater(len(plan.waypoints), 10)
        self.assertGreater(plan.sweep_length_m, 0.0)
        self.assertGreaterEqual(plan.coverage_ratio, 0.95)
        self.assertAlmostEqual(
            plan.total_length_m,
            plan.sweep_length_m + plan.transition_length_m,
            places=6,
        )

        # Every segment (both sweep and transition) must never enter any raw NFZ.
        for a, b in zip(plan.waypoints, plan.waypoints[1:]):
            for nfz in NO_FLY_ZONES:
                self.assertFalse(
                    segment_intersects_polygon(a, b, nfz),
                    msg=f"Segment {a}->{b} intruded into no-fly zone!",
                )

    def test_optimize_heading_improves_over_worst_orientation(self):
        sweep = optimize_heading(
            PV_POLYGON,
            NO_FLY_ZONES,
            swath_spacing=12.0,
            angle_step_deg=5.0,
            buffer_m=2.0,
        )
        self.assertEqual(len(sweep.records), 36)
        self.assertLess(sweep.best.total_length_m, sweep.worst.total_length_m)
        self.assertLessEqual(sweep.best.turn_count, sweep.worst.turn_count)

    def test_split_cpp_into_sorties_respects_budget_and_reports_infeasible(self):
        plan = generate_cpp_path(
            PV_POLYGON, NO_FLY_ZONES, swath_spacing=12.0, heading_deg=25.0, buffer_m=2.0
        )
        split = split_cpp_into_sorties(
            plan.waypoints,
            depot=DEPOT,
            max_sortie_length_m=950.0,
            no_fly_zones=NO_FLY_ZONES,
            buffer_m=2.0,
        )
        self.assertTrue(split.feasible)
        self.assertGreaterEqual(len(split.sorties), 2)
        for sortie in split.sorties:
            self.assertEqual(sortie.waypoints[0], DEPOT)
            self.assertEqual(sortie.waypoints[-1], DEPOT)
            self.assertLessEqual(sortie.length_m, 950.0 + 1e-6)
            for a, b in zip(sortie.waypoints, sortie.waypoints[1:]):
                for nfz in NO_FLY_ZONES:
                    self.assertFalse(segment_intersects_polygon(a, b, nfz))

        # Tight budget smaller than farthest point round-trip -> infeasible.
        infeasible = split_cpp_into_sorties(
            plan.waypoints,
            depot=DEPOT,
            max_sortie_length_m=150.0,
            no_fly_zones=NO_FLY_ZONES,
            buffer_m=2.0,
        )
        self.assertFalse(infeasible.feasible)
        self.assertTrue(len(infeasible.reason) > 0)

    def test_sortie_split_preserves_every_sweep_segment_and_buffer_clearance(self):
        from week03.cpp.pv_cpp import inflate_convex_polygon, segment_enters_convex_interior

        plan = generate_cpp_path(
            PV_POLYGON, NO_FLY_ZONES, swath_spacing=12.0, heading_deg=25.0, buffer_m=2.0
        )
        split = split_cpp_into_sorties(
            plan.waypoints,
            depot=DEPOT,
            max_sortie_length_m=950.0,
            no_fly_zones=NO_FLY_ZONES,
            buffer_m=2.0,
        )
        self.assertTrue(split.feasible)

        # Every original consecutive waypoint edge (including every sweep segment) must be flown.
        flown_edges = [
            (a, b) for s in split.sorties for a, b in zip(s.waypoints, s.waypoints[1:])
        ]
        for seg_a, seg_b in plan.sweep_segments:
            mid = ((seg_a[0] + seg_b[0]) * 0.5, (seg_a[1] + seg_b[1]) * 0.5)
            # Check midpoint lies on at least one flown edge.
            covered = any(
                abs((mid[0] - a[0]) * (b[1] - a[1]) - (mid[1] - a[1]) * (b[0] - a[0]))
                <= 1e-4 * max(1.0, math.dist(a, b))
                and min(a[0], b[0]) - 1e-4 <= mid[0] <= max(a[0], b[0]) + 1e-4
                and min(a[1], b[1]) - 1e-4 <= mid[1] <= max(a[1], b[1]) + 1e-4
                for a, b in flown_edges
            )
            self.assertTrue(covered, msg=f"Sweep segment {seg_a}->{seg_b} was dropped during sortie split!")

        # No transition segment across headings may enter the interior of buffered NFZ (2.0 m).
        buf_nfzs = tuple(inflate_convex_polygon(z, 2.0) for z in NO_FLY_ZONES)
        plan_40 = generate_cpp_path(
            PV_POLYGON, NO_FLY_ZONES, swath_spacing=12.0, heading_deg=40.0, buffer_m=2.0
        )
        for a, b in zip(plan_40.waypoints, plan_40.waypoints[1:]):
            for bnfz in buf_nfzs:
                self.assertFalse(segment_enters_convex_interior(a, b, bnfz))

        # Depot inside NFZ must report infeasible rather than silently flying through NFZ.
        nfz_center = (
            sum(p[0] for p in NO_FLY_ZONES[0]) / len(NO_FLY_ZONES[0]),
            sum(p[1] for p in NO_FLY_ZONES[0]) / len(NO_FLY_ZONES[0]),
        )
        bad_depot = split_cpp_into_sorties(
            plan.waypoints,
            depot=nfz_center,
            max_sortie_length_m=950.0,
            no_fly_zones=NO_FLY_ZONES,
            buffer_m=2.0,
        )
        self.assertFalse(bad_depot.feasible)

    def test_boustrophedon_cell_decomposition_splits_around_nfz(self):
        from week03.cpp.pv_cpp import BoustrophedonCell

        # Default PV field with central NFZ at heading=25 deg splits into 4 obstacle-free cells.
        plan = generate_cpp_path(
            PV_POLYGON, NO_FLY_ZONES, swath_spacing=12.0, heading_deg=25.0, buffer_m=2.0
        )
        self.assertEqual(len(plan.cells), 4)
        self.assertTrue(all(isinstance(c, BoustrophedonCell) for c in plan.cells))
        self.assertEqual([c.cell_id for c in plan.cells], [1, 2, 3, 4])
        # Flattening all cells reproduces every sweep segment in exact flight order.
        flattened = tuple(seg for cell in plan.cells for seg in cell.segments)
        self.assertEqual(flattened, plan.sweep_segments)

        # Convex rectangle without NFZ produces exactly 1 cell with alternating sweep directions.
        rect = ((0.0, 0.0), (100.0, 0.0), (100.0, 48.0), (0.0, 48.0))
        simple = generate_cpp_path(rect, (), swath_spacing=12.0, heading_deg=0.0, buffer_m=0.0)
        self.assertEqual(len(simple.cells), 1)
        segs = simple.cells[0].segments
        self.assertGreaterEqual(len(segs), 4)
        for s1, s2 in zip(segs, segs[1:]):
            dir1 = s1[1][0] - s1[0][0]
            dir2 = s2[1][0] - s2[0][0]
            self.assertLess(dir1 * dir2, 0.0, msg="Adjacent rows inside a cell must alternate direction")

    def test_exact_breakpoint_insertion_maximizes_sortie_utilization(self):
        # Analytic test: depot=(0,0), lead path reaches (0,30) with used=150 m, then a 120 m sweep
        # (0,30)->(120,30). With L_max=300 m, exact breakpoint solves 150 + x + hypot(x, 30) = 300,
        # giving x = 72.0 m (72^2 + 30^2 = 78^2). Without mid-edge breakpoint, sortie 1 would return
        # early at (0,30) with only 180 m used.
        wps = ((0.0, 10.0), (60.0, 10.0), (60.0, 20.0), (0.0, 20.0), (0.0, 30.0), (120.0, 30.0))
        split = split_cpp_into_sorties(
            wps, depot=(0.0, 0.0), max_sortie_length_m=300.0, no_fly_zones=(), buffer_m=0.0
        )
        self.assertTrue(split.feasible)
        self.assertEqual(len(split.sorties), 2)
        self.assertEqual(len(split.breakpoints), 1)
        bp = split.breakpoints[0]
        self.assertAlmostEqual(bp[0], 72.0, delta=1e-2)
        self.assertAlmostEqual(bp[1], 30.0, delta=1e-6)
        # Sortie 1 utilizes virtually the entire 300 m budget.
        self.assertGreater(split.sorties[0].length_m, 299.5)
        self.assertLessEqual(split.sorties[0].length_m, 300.0 + 1e-6)
        # Handoff continuity: breakpoint is both the last mission point of sortie 1 and first of sortie 2.
        self.assertEqual(split.sorties[0].waypoints[-2], bp)
        self.assertEqual(split.sorties[1].waypoints[1], bp)

        # Also verify on the real PV field scenario with NFZ.
        plan = generate_cpp_path(
            PV_POLYGON, NO_FLY_ZONES, swath_spacing=12.0, heading_deg=25.0, buffer_m=2.0
        )
        pv_split = split_cpp_into_sorties(
            plan.waypoints,
            depot=DEPOT,
            max_sortie_length_m=950.0,
            no_fly_zones=NO_FLY_ZONES,
            buffer_m=2.0,
        )
        self.assertTrue(pv_split.feasible)
        self.assertGreaterEqual(len(pv_split.breakpoints), 1)
        for s in pv_split.sorties:
            self.assertLessEqual(s.length_m, 950.0 + 1e-6)
            for a, b in zip(s.waypoints, s.waypoints[1:]):
                for nfz in NO_FLY_ZONES:
                    self.assertFalse(segment_intersects_polygon(a, b, nfz))

    def test_optimize_heading_turn_penalty_and_camera_param_resolution(self):
        from week03.cpp.pv_cpp import resolve_swath_params

        # Turn penalty prefers fewer turns on an elongated rectangle.
        rect = ((0.0, 0.0), (160.0, 0.0), (160.0, 40.0), (0.0, 40.0))
        penalized = optimize_heading(
            rect, (), swath_spacing=10.0, angle_step_deg=15.0, buffer_m=0.0, turn_penalty_m=20.0
        )
        self.assertEqual(penalized.best.heading_deg, 0.0)
        self.assertLess(penalized.best.turn_count, penalized.worst.turn_count)

        with self.assertRaises(ValueError):
            optimize_heading(rect, (), swath_spacing=10.0, turn_penalty_m=-5.0)

        # Camera parameter resolution helper.
        sp_def, fp_def = resolve_swath_params()
        self.assertEqual(sp_def, 12.0)
        self.assertIsNone(fp_def)

        sp_cam, fp_cam = resolve_swath_params(altitude_m=30.0, hfov_deg=60.0, side_overlap=0.20)
        exp_fp, exp_sp = compute_swath_spacing(30.0, 60.0, 0.20)
        self.assertAlmostEqual(sp_cam, exp_sp, places=9)
        self.assertAlmostEqual(fp_cam, exp_fp, places=9)

        # Mixing explicit spacing with camera parameters, or partial camera args, must raise.
        with self.assertRaises(ValueError):
            resolve_swath_params(spacing=12.0, altitude_m=30.0, hfov_deg=60.0, side_overlap=0.20)
        with self.assertRaises(ValueError):
            resolve_swath_params(altitude_m=30.0, hfov_deg=60.0)

    def test_regression_grazing_nfz_edge_and_narrow_corridor_and_tiny_overshoot(self):
        from week03.cpp.pv_cpp import inflate_convex_polygon, segment_enters_convex_interior

        # 1. Critical regression: scanline landing directly on the upper edge of buffered NFZ
        # must NOT be flagged as entering interior or dropped during sortie splitting.
        plan_16 = generate_cpp_path(
            PV_POLYGON, NO_FLY_ZONES, swath_spacing=16.0, heading_deg=25.0, buffer_m=2.0
        )
        buf_nfzs = tuple(inflate_convex_polygon(z, 2.0) for z in NO_FLY_ZONES)
        for a, b in zip(plan_16.waypoints, plan_16.waypoints[1:]):
            for bnfz in buf_nfzs:
                self.assertFalse(
                    segment_enters_convex_interior(a, b, bnfz),
                    msg=f"Boundary-grazing segment {a}->{b} falsely flagged as entering buffered NFZ",
                )
        split_16 = split_cpp_into_sorties(
            plan_16.waypoints,
            depot=DEPOT,
            max_sortie_length_m=5000.0,
            no_fly_zones=NO_FLY_ZONES,
            buffer_m=2.0,
        )
        self.assertTrue(split_16.feasible)
        self.assertEqual(len(split_16.sorties), 1)
        flown_edges = list(zip(split_16.sorties[0].waypoints, split_16.sorties[0].waypoints[1:]))
        for seg_a, seg_b in plan_16.sweep_segments:
            mid = ((seg_a[0] + seg_b[0]) * 0.5, (seg_a[1] + seg_b[1]) * 0.5)
            covered = any(
                abs((mid[0] - a[0]) * (b[1] - a[1]) - (mid[1] - a[1]) * (b[0] - a[0]))
                <= 1e-4 * max(1.0, math.dist(a, b))
                and min(a[0], b[0]) - 1e-4 <= mid[0] <= max(a[0], b[0]) + 1e-4
                and min(a[1], b[1]) - 1e-4 <= mid[1] <= max(a[1], b[1]) + 1e-4
                for a, b in flown_edges
            )
            self.assertTrue(covered, msg=f"Grazing sweep segment {seg_a}->{seg_b} was dropped!")

        # 2. Important regression: tiny (5e-7 m) budget overshoot on first edge must stay feasible.
        # Edge (10, 0) -> (60, 0) with depot (0, 0): round-trip via edge is 10 + 50 + 60 = 120.0 m.
        # Setting max_sortie_length_m = 120.0 - 5e-7 passes endpoint round-trip (120? Wait: farthest
        # endpoint (60,0) round-trip is 120.0! Use (50,0)->(50,10): (50,0) rt=100, (50,10) rt=101.98,
        # full edge = 50 + 10 + hypot(50,10) = 110.99019513592785 m).
        exact_len = 50.0 + 10.0 + math.hypot(50.0, 10.0)
        tiny_over = split_cpp_into_sorties(
            ((50.0, 0.0), (50.0, 10.0)),
            depot=(0.0, 0.0),
            max_sortie_length_m=exact_len - 5e-7,
            no_fly_zones=(),
            buffer_m=0.0,
        )
        self.assertTrue(tiny_over.feasible, msg=f"Tiny overshoot falsely failed: {tiny_over.reason}")
        for s in tiny_over.sorties:
            self.assertLessEqual(s.length_m, exact_len - 5e-7 + 1e-6)

        # 3. Important regression: two NFZs with a narrow 0.3 m buffered gap must not crash.
        outer = ((0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0))
        nfz_left = ((30.0, 20.0), (45.0, 20.0), (45.0, 40.0), (30.0, 40.0))
        # Buffered by 2.0 m: left ends at x=47.0, right starts at x=47.3 -> 0.3 m corridor (< 0.5 m).
        nfz_right = ((49.3, 20.0), (65.0, 20.0), (65.0, 40.0), (49.3, 40.0))
        narrow_plan = generate_cpp_path(
            outer, (nfz_left, nfz_right), swath_spacing=10.0, heading_deg=0.0, buffer_m=2.0
        )
        self.assertGreater(len(narrow_plan.waypoints), 2)

    def test_validation_rejects_nan_inf_bool_and_degenerate_inputs(self):
        from week03.cpp.pv_cpp import resolve_swath_params

        # resolve_swath_params returns float even for int input, and rejects nan/inf/bool.
        sp_int, fp_int = resolve_swath_params(spacing=12)
        self.assertIsInstance(sp_int, float)
        self.assertIsNone(fp_int)
        for bad in (float("nan"), float("inf"), True, False, -1.0, 0.0):
            with self.assertRaises(ValueError):
                resolve_swath_params(spacing=bad)
        with self.assertRaises(ValueError):
            compute_swath_spacing(float("nan"), 60.0, 0.2)
        with self.assertRaises(ValueError):
            compute_swath_spacing(30.0, True, 0.2)
        with self.assertRaises(ValueError):
            compute_swath_spacing(30.0, 60.0, False)
        with self.assertRaises(ValueError):
            optimize_heading(PV_POLYGON, (), swath_spacing=12.0, angle_step_deg=float("nan"))
        with self.assertRaises(ValueError):
            optimize_heading(PV_POLYGON, (), swath_spacing=12.0, turn_penalty_m=float("nan"))
        with self.assertRaises(ValueError):
            optimize_heading(PV_POLYGON, (), swath_spacing=12.0, turn_penalty_m=float("inf"))
        with self.assertRaises(ValueError):
            generate_cpp_path((), (), swath_spacing=12.0)
        with self.assertRaises(ValueError):
            generate_cpp_path(((0.0, 0.0), (10.0, 0.0)), (), swath_spacing=12.0)
        with self.assertRaises(ValueError):
            generate_cpp_path(PV_POLYGON, (), swath_spacing=12.0, footprint_m=-5.0)
        with self.assertRaises(ValueError):
            split_cpp_into_sorties(((0.0, 0.0), (10.0, 0.0)), max_sortie_length_m=100.0, buffer_m=-1.0)
