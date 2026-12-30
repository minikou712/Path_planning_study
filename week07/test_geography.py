"""坐标顺序、像元中心、漏检山脊、缺测、返航和指向几何回归。"""

from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


GEO = all(find_spec(module) for module in ('numpy', 'rasterio', 'pyproj'))
if GEO:
    import numpy as np
    from rasterio.io import MemoryFile
    from rasterio.transform import Affine

    from week07.mission import analyse, read_inspection
    from week07.navigation import roundtrip_error, utm_epsg, waypoint_attitudes, wgs84_to_utm
    from week07.terrain import Terrain


@unittest.skipUnless(GEO, '使用含 Rasterio 和 PyProj 的地理环境')
class GeodesyTests(unittest.TestCase):
    def test_utm_known_origin_and_south(self):
        points = np.array([[117., 0.], [118.132, 30.143]])
        epsg, xy = wgs84_to_utm(points)
        self.assertEqual(epsg, 32650)
        np.testing.assert_allclose(xy[0], [500000., 0.], atol=1e-6)
        self.assertLess(max(roundtrip_error(points, epsg, xy)), 1e-5)
        self.assertEqual(utm_epsg(117, -1), 32750)
        self.assertEqual(utm_epsg(180, 10), 32660)
        with self.assertRaises(ValueError):
            wgs84_to_utm([[30., 118.]])

    def test_rotated_utm_geotiff_with_scale_offset_and_nodata(self):
        transform = Affine(20, 1, 600000, 1, -20, 3334000)
        with MemoryFile() as mem:
            with mem.open(driver='GTiff', width=3, height=2, count=1, dtype='int16',
                          crs='EPSG:32650', transform=transform, nodata=-999) as ds:
                ds.write(np.array([[1, 2, -999], [0, 0, 0]], dtype=np.int16), 1)
                ds.scales = (2.,)
                ds.offsets = (-3.,)
            with mem.open() as ds:
                terrain = Terrain.read(ds)
        self.assertEqual(terrain.elevation(0, 0), -1.)
        self.assertEqual(terrain.elevation(1, 0), 1.)
        self.assertIsNone(terrain.elevation(1.1, 0))
        pixels = [[0, 0], [2, 1]]
        lonlat = terrain.lonlat(pixels)
        np.testing.assert_allclose(terrain.pixels(lonlat), pixels, atol=1e-7)
        _, xy = wgs84_to_utm(lonlat)
        np.testing.assert_allclose(xy[0], [600010.5, 3333990.5], rtol=0, atol=1e-6)

    def test_azimuth_holds_during_vertical_move(self):
        yaw, pitch, _ = waypoint_attitudes([[0, 0], [.01, 0], [.01, 0], [.01, .01]], [5, 5, 10, 10])
        np.testing.assert_allclose(yaw, [90, 90, 0, 0], atol=1e-8)
        np.testing.assert_allclose(pitch, -90)

    def test_oblique_target_true_north_and_missing_elevation(self):
        # 赤道上东移 0.001° 约为 111.31949 m。
        yaw, pitch, mode = waypoint_attitudes([[0, 0], [0, .001]], [111.31949, 80],
                                                [[.001, 0, 0], [-.001, .001, np.nan]])
        self.assertAlmostEqual(yaw[0], 90)
        self.assertAlmostEqual(pitch[0], -45, places=5)
        self.assertTrue(np.isnan(pitch[1]))
        self.assertEqual(mode[1], 'target_unknown')


@unittest.skipUnless(GEO, '使用含 Rasterio 和 PyProj 的地理环境')
class ClearanceTests(unittest.TestCase):
    def terrain(self, grid):
        return Terrain(grid, Affine(.001, 0, 117.9995, 0, -.001, 30.0005), 4326)

    def test_interior_bilinear_extremum_away_from_midpoint(self):
        # 净空 30 - 60t + 80t²。端点与中点均达到 20 m，内部最低仅 18.75 m。
        surface = self.terrain([[0, 40], [40, 0]])
        check = surface.segment((0, 0, 30), (1, 1, 50))
        self.assertAlmostEqual(check.t, .375)
        self.assertAlmostEqual(check.minimum_m, 18.75)
        self.assertEqual(check.status(20), 'below')
        self.assertEqual(check.status(18.75), 'pass')

    def test_ridge_and_reverse_direction(self):
        surface = self.terrain([[0, 35, 0, 0], [0, 35, 0, 0]])
        a, b = (0, .4, 50), (3, .4, 50)
        self.assertAlmostEqual(surface.segment(a, b).minimum_m, 15)
        self.assertAlmostEqual(surface.segment(b, a).t, 2 / 3)
        self.assertEqual(surface.segment((1, 1, 80), (1, 1, 60)).minimum_m, 25)

    def test_hole_edge_and_outside_are_distinct(self):
        surface = self.terrain([[0, 0, 0], [0, np.nan, 0], [0, 0, 0]])
        self.assertEqual(surface.segment((0, 0, 25), (2, 0, 25)).status(25), 'pass')
        self.assertEqual(surface.segment((0, 1, 25), (2, 1, 25)).status(25), 'unknown')
        self.assertEqual(surface.segment((0, 1, 25), (-1, 1, 25)).missing, 'outside')
        violation = surface.segment((0, 0, 15), (1, 1, 50))
        self.assertEqual(violation.status(25), 'below')
        self.assertEqual(violation.missing, 'nodata')

    def test_csv_checks_automatic_return_and_rejects_mixed_height(self):
        surface = self.terrain([[0, 40, 0], [0, 0, 0], [0, 0, 0]])
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'points.csv'
            csv_text = ('id,longitude,latitude,source,agl_m,altitude_m\n'
                        'home,118,30,test,50,\nA,118.001,29.998,test,50,\nB,118.002,30,test,,50\n')
            path.write_text(csv_text, encoding='utf-8')
            mission = read_inspection(path, surface)
            summary, rows, issues = analyse(surface, mission)
            self.assertEqual(summary['return_status'], 'below')
            self.assertEqual(summary['below_waypoints'], 0)
            self.assertEqual(len(rows), 4)
            self.assertEqual(len(issues), 1)
            self.assertTrue(issues[0]['returning'])
            self.assertAlmostEqual(issues[0]['min_known_m'], 10.)
            path.write_text(csv_text.replace('test,,50', 'test,50,50'), encoding='utf-8')
            with self.assertRaises(ValueError):
                read_inspection(path, surface)

    def test_missing_surface_is_not_used_to_make_altitudes(self):
        surface = self.terrain([[0, np.nan], [0, 0]])
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'points.csv'
            path.write_text('id,longitude,latitude,source\nhome,118,30,test\nA,118.001,30,test\n'
                            'home,118,30,test\n', encoding='utf-8')
            summary, rows, issues = analyse(surface, read_inspection(path, surface))
        self.assertEqual(summary['status'], 'unknown')
        self.assertEqual(len(rows), 3)
        self.assertIsNone(rows[1]['altitude_m'])
        self.assertEqual(len(issues), 2)
        self.assertIn('nodata', issues[0]['reason'])
