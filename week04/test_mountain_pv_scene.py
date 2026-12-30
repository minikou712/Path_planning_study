"""第 4 周场景验收。仅渲染测试需要 Plotly。"""

from importlib.util import find_spec
import json
from math import dist, radians, sin
from pathlib import Path
import random
from tempfile import TemporaryDirectory
import unittest

from week04.mountain_pv_scene import build_figure, build_scene, save_html


class MountainSceneTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = build_scene()

    def test_seed_and_all_data(self):
        state = random.getstate()
        first = self.scene.to_dict()
        self.assertEqual(first, build_scene(seed=42).to_dict())
        second = build_scene(seed=43).to_dict()
        for key in ("hills", "dem", "panels", "obstacles", "faults", "depot"):
            self.assertNotEqual(first[key], second[key])
        self.assertEqual(state, random.getstate())
        self.assertEqual(json.loads(json.dumps(first, allow_nan=False))["counts"]["faults"], 60)
        self.assertEqual(json.loads(json.dumps(self.scene.summary()))["config"]["seed"], 42)

    def test_terrain_scales_and_dem(self):
        scene = self.scene
        self.assertEqual(len(scene.hills), 5)
        for hill in scene.hills:
            self.assertTrue(60 <= hill.cx <= 340 and 60 <= hill.cy <= 340)
            self.assertTrue(18 <= hill.amplitude <= 42 and 45 <= hill.sigma <= 85)
        xs, ys, grid = scene.sample_dem_grid(95)
        self.assertEqual(xs, [0, 95, 190, 285, 380, 400])
        self.assertEqual(grid[2][1], scene.eval_terrain_z(xs[1], ys[2]))
        self.assertEqual(scene.z_max, max(map(max, scene.Z)))

    def test_gradient_central_difference(self):
        h = .0001
        z = self.scene.eval_terrain_z
        for x, y in [(0, 0), (20, 30), (155.2, 181), (390, 370)]:
            dx, dy = self.scene.eval_terrain_gradient(x, y)
            self.assertAlmostEqual(dx, (z(x+h, y) - z(x-h, y)) / (2*h), places=7)
            self.assertAlmostEqual(dy, (z(x, y+h) - z(x, y-h)) / (2*h), places=7)

    def test_panel_geometry_and_buffer(self):
        scene = self.scene
        self.assertGreaterEqual(len(scene.panels), 300)
        margin = scene.config.buffer_m
        for panel in scene.panels:
            sw, se, ne, nw = panel.corners
            self.assertAlmostEqual(dist(sw, se), 14)
            self.assertAlmostEqual(dist(sw, nw), 4)
            self.assertAlmostEqual(nw[2] - sw[2], 4 * sin(radians(25)))
            self.assertAlmostEqual(panel.center[2] - panel.terrain_z, 1.5)
            self.assertTrue(0 <= sw[0] < ne[0] <= 400 and 0 <= sw[1] < ne[1] <= 400)
            for box in scene.nfzs + scene.obstacles:
                self.assertTrue(ne[0] < box.x_min - margin or sw[0] > box.x_max + margin
                                or ne[1] < box.y_min - margin or sw[1] > box.y_max + margin)
            # 逐米沿长边、分四段沿短边独立检查整个板面。
            for i in range(15):
                for j in range(5):
                    point = (sw[0] + i, sw[1] + j * (nw[1] - sw[1]) / 4,
                             sw[2] + j * (nw[2] - sw[2]) / 4)
                    self.assertGreater(scene.terrain_clearance(point), 0)

    def test_depot_and_all_fault_pairs(self):
        s = self.scene
        self.assertAlmostEqual(s.terrain_clearance(s.depot), .5)
        self.assertTrue(s.is_point_safe(s.depot))
        self.assertEqual(len(s.faults), 60)
        self.assertEqual(len({f.panel_id for f in s.faults}), 60)
        panels = {p.panel_id: p for p in s.panels}
        for fault in s.faults:
            self.assertEqual(fault.p_fault, panels[fault.panel_id].center)
            x, y, z = fault.p_fault
            self.assertEqual(fault.p_inspect, (x, y, z + 12))
            self.assertTrue(s.is_point_safe(fault.p_fault, obstacle_margin=3, nfz_margin=3))
            self.assertTrue(s.is_point_safe(fault.p_inspect, min_terrain_clearance=12))
            self.assertAlmostEqual(s.terrain_clearance(fault.p_inspect), 13.5)
            self.assertTrue(s.is_segment_safe(fault.p_fault, fault.p_inspect))

    def test_custom_scene(self):
        s = build_scene(width=300, height=200, n_hills=0, s_x=0, s_y=0,
                        inspect_offset=25, n_faults=10, dem_step_m=7)
        self.assertEqual((s.xs[-1], s.ys[-1]), (300, 200))
        self.assertEqual(s.max_slope_deg, 0)
        self.assertEqual(len(s.faults), 10)
        self.assertTrue(all(s.terrain_clearance(f.p_inspect) == 26.5 for f in s.faults))

    def test_mountain_crossing(self):
        s = self.scene
        p, q = (0, 180, 45), (400, 180, 45)
        self.assertTrue(s.is_point_safe(p) and s.is_point_safe(q))
        self.assertLess(s.terrain_clearance((100, 180, 45)), 0)
        self.assertFalse(s.is_segment_safe(p, q))
        self.assertTrue(s.is_segment_safe((0, 180, 100), (400, 180, 100)))

    def test_tower_and_overflight(self):
        s = self.scene
        top = s.obstacles[3].z_max
        p, q = (90, 303, top), (130, 303, top)
        self.assertTrue(s.is_point_safe(p) and s.is_point_safe(q))
        self.assertFalse(s.is_segment_safe(p, q, step_m=100))
        self.assertTrue(s.is_segment_safe((90, 303, top+1), (130, 303, top+1)))
        self.assertFalse(s.is_point_safe((113, 303, top+1), obstacle_margin=1))
        self.assertFalse(s.is_segment_safe((113, 303, top+5), (113, 303, top-2)))

    def test_vertical_nfz_and_margin(self):
        s = self.scene
        for box in s.nfzs:
            p = (box.x_min - 1, box.y_min, 10000)
            q = (box.x_max + 1, box.y_min, 10000)
            self.assertTrue(s.is_point_safe(p) and s.is_point_safe(q))
            self.assertFalse(s.is_point_safe(p, nfz_margin=1))
            self.assertFalse(s.is_segment_safe(p, q, step_m=1000))
            self.assertFalse(s.is_segment_safe(q, p, step_m=1000))

    def test_boundary_and_zero_length(self):
        s = self.scene
        p = (0, 400, s.eval_terrain_z(0, 400) + 5)
        self.assertTrue(s.is_segment_safe(p, p, 5))
        self.assertFalse(s.is_segment_safe(p, p, 5.01))
        self.assertFalse(s.is_segment_safe((0, 400, 100), p, 6, step_m=500))
        self.assertFalse(s.is_point_safe((-.01, 400, 100)))
        self.assertFalse(s.is_point_safe((0, 400, float("nan"))))

    def test_invalid_parameters(self):
        s = self.scene
        for value in (0, -1, float("inf"), float("nan")):
            with self.assertRaises(ValueError):
                s.sample_dem_grid(value)
            with self.assertRaises(ValueError):
                s.is_segment_safe(s.depot, s.depot, step_m=value)
        with self.assertRaises(ValueError):
            s.is_point_safe(s.depot, nfz_margin=-1)
        for options in (dict(n_faults=5000), dict(n_faults=-1), dict(inspect_offset=0), dict(width=0)):
            with self.assertRaises(ValueError):
                build_scene(**options)

    @unittest.skipUnless(find_spec("plotly"), "需要 Plotly 渲染")
    def test_offline_render(self):
        fig = build_figure(self.scene)
        self.assertEqual(fig.layout.scene.aspectmode, "data")
        self.assertEqual(len({t.name for t in fig.data}), 8)
        self.assertTrue(all(t.showlegend for t in fig.data))
        dem, panels, obstacles, nfz, faults, inspections, links, depot = fig.data
        self.assertTrue(dem.contours.z.project.z)
        self.assertEqual(panels.type, "mesh3d")
        self.assertEqual(len(panels.i), 2 * len(self.scene.panels))
        self.assertEqual(len(panels.x), 4 * len(self.scene.panels))
        self.assertEqual([len(t.x) for t in fig.data[2:]], [40, 16, 60, 60, 180, 1])
        self.assertLess(nfz.opacity, obstacles.opacity)
        self.assertEqual(inspections.marker.symbol, "diamond")
        self.assertEqual(links.line.dash, "dash")
        with TemporaryDirectory() as folder:
            path = Path(folder) / "scene.html"
            save_html(self.scene, path)
            html = path.read_text(encoding="utf-8")
            self.assertIn("Plotly.newPlot(", html)
            self.assertIn("plotly.js v", html.lower())
            self.assertNotRegex(html, r"<script[^>]*\bsrc=")


if __name__ == "__main__":
    unittest.main()
