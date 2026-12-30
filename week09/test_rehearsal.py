"""预演的速度曲线、直返分支、地理围栏和原始 KMZ 回归。"""

from importlib.util import find_spec
from tempfile import TemporaryDirectory
from pathlib import Path
import unittest
from xml.etree import ElementTree as ET
from zipfile import ZipFile


GEO = all(find_spec(name) for name in ('numpy', 'rasterio', 'pyproj'))
if GEO:
    from rasterio.transform import Affine
    from week07.navigation import GEOD
    from week07.terrain import Terrain
    from week08.missions import Point, closed_segment
    from week09.earth import EarthPreview
    from week09.flight import Model, direct_return, motion, rehearse, zone_rings, zone_status


@unittest.skipUnless(GEO, '需要第 7 周地理环境')
class FlightTests(unittest.TestCase):
    def setUp(self):
        self.model = Model()
        self.grid = Terrain([[100, 245, 100], [100, 100, 100], [100, 100, 100]],
                            Affine(.001, 0, 117.9995, 0, -.001, 30.0005), 4326)
        self.home = (0, 0, 100)
        self.pos = (2, 0, 150)

    def test_stop_at_each_point_and_shortest_heading(self):
        self.assertEqual(motion(2., 0., 3., 358., self.model), (2., 1.))
        self.assertEqual(motion(12., 0., 3., 0., self.model), (5.5, 1.5))
        self.assertEqual(motion(2., 0., 3., 180., self.model), (4., 2.))
        self.assertEqual(motion(50., 50., 3., 0., self.model), (26., 1.))
        with self.assertRaises(ValueError):
            Model(rth_m=float('nan'))

    def test_return_boundaries_do_not_force_descent(self):
        self.assertEqual(direct_return(self.grid, self.pos, self.home, 5., self.model), (None, None))
        self.assertEqual(direct_return(self.grid, self.pos, self.home, 50., self.model)[0], 150.)
        height, check = direct_return(self.grid, self.pos, self.home, 50.001, self.model)
        self.assertEqual(height, 220.)
        self.assertEqual(check.minimum_m, -25.)
        self.assertEqual(check.t, .5)
        self.assertEqual(direct_return(self.grid, (2, 0, 300), self.home, 90., self.model)[0], 300.)

    def test_near_fifty_metres_uses_geodesic_distance(self):
        # 中央经线附近，50.01 m 投影到 UTM 后略小于 50 m。
        grid = Terrain([[100, 100], [100, 100]], Affine(.001, 0, 116.9995, 0, -.001, 30.0005), 4326)
        lon, lat, _ = GEOD.fwd(117., 30., 90., 50.01)
        points = [Point(0, 117., 30., 150., 100., 90., -90., False),
                  Point(1, lon, lat, 150., 100., 90., -90., False)]
        _, rows, _, _ = rehearse(closed_segment(points, 0, 1), grid, 3., self.model)
        self.assertEqual(rows[1]['direct_height_m'], 120.)
        self.assertAlmostEqual(rows[1]['home_distance_m'], 50.01)

    def test_gap_in_alternative_rth_is_unknown(self):
        self.grid.z[0, 1] = float('nan')
        _, check = direct_return(self.grid, self.pos, self.home, 100., self.model)
        self.assertEqual(check.status(25.), 'unknown')

    def test_retracing_and_direct_return_differ(self):
        points = [Point(i, lon, lat, 150., 100., 90., -90., i > 0)
                  for i, (lon, lat) in enumerate([(118., 30.), (118., 29.998),
                                                  (118.002, 29.998), (118.002, 30.)])]
        segment = closed_segment(points, 0, 3)
        stats, rows, player, agl = rehearse(segment, self.grid, 3., self.model)
        self.assertEqual(stats['points'], 7)
        self.assertEqual(stats['photos'], 3)
        self.assertAlmostEqual(stats['minimum_m'], 50.)
        self.assertAlmostEqual(stats['direct_min_m'], -25.)
        self.assertEqual(stats['direct_index'], 3)
        self.assertEqual(stats['max_turn_deg'], 180.)
        self.assertEqual([r['phase'] for r in rows], ['outbound']*3 + ['return']*3)
        self.assertEqual(rows[0]['zone'], 'unchecked')
        self.assertEqual(rows[0]['departure_s'] - rows[0]['arrival_s'], 3.5)
        self.assertEqual(player['turn'], 3)
        self.assertEqual(agl, [50.]*7)
        self.assertAlmostEqual(player['duration'], player['frames'][-1][7] + stats['landing_s'], places=3)
        self.assertAlmostEqual(stats['energy_wh'], self.model.energy(stats['duration_s'], 50.), places=3)

    def test_zones_include_crossings_and_boundary(self):
        ring = [[118.0005, 30.], [118.0015, 30.], [118.0015, 29.999],
                [118.0005, 29.999], [118.0005, 30.]]
        feature = {'geometry': {'type': 'Polygon', 'coordinates': [ring]}}
        zones = {'type': 'FeatureCollection', 'features': [feature]}
        rings = zone_rings(zones, self.grid)
        self.assertEqual(zone_status([0, .5], [2, .5], rings), 'intersects')
        self.assertEqual(zone_status([0, 0], [2, 0], rings), 'intersects')
        self.assertEqual(zone_status([0, 2], [2, 2], rings), 'clear')
        feature['geometry']['coordinates'].append(ring)
        with self.assertRaises(ValueError):
            zone_rings(zones, self.grid)

    def test_no_action_sample_and_earth_height(self):
        points = [Point(0, 118., 30., 150., 100., -90., -90., False),
                  Point(1, 118., 29.999, 149., 100., -90., -90., True)]
        segment = closed_segment(points, 0, 1)
        stats, _, player, agl = rehearse(segment, self.grid, 3., self.model, actions=False)
        self.assertEqual(stats['photos'], 0)
        self.assertIsNone(player['frames'][0][4])
        preview = EarthPreview()
        preview.add('test', 'minimal.kmz', segment, stats, agl, sample=True)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'earth.kmz'
            preview.save(path)
            with ZipFile(path) as kmz:
                self.assertEqual(kmz.namelist(), ['doc.kml'])
                xml = ET.fromstring(kmz.read('doc.kml'))
        track = xml.find('.//{*}LineString')
        self.assertEqual(track.findtext('{*}altitudeMode'), 'relativeToGround')
        coords = track.findtext('{*}coordinates').split()
        self.assertEqual([float(item.split(',')[2]) for item in coords], [0., 50., 49., 50., 0.])

    def test_wrong_takeoff_origin_rejected(self):
        points = [Point(i, 118., 30. - i*.001, 150., 99., 0., -90., False) for i in range(2)]
        with self.assertRaises(ValueError):
            rehearse(closed_segment(points, 0, 1), self.grid, 3., self.model)
