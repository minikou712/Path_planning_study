"""实体障碍物的连续距离、返航垂线和离线绕行回归。"""

from importlib.util import find_spec
import unittest


GEO = all(find_spec(name) for name in ('numpy', 'rasterio', 'pyproj'))
if GEO:
    from rasterio.transform import Affine
    from week07.terrain import Terrain
    from week08.missions import Point, closed_segment
    from week09.flight import Model, rehearse
    from week09.obstacles import Obstacles, segment_distance


def feature(geometry, coordinates, **props):
    return dict(type='FeatureCollection', features=[
        dict(type='Feature', properties=dict(name='test', radius_m=.2, **props),
             geometry=dict(type=geometry, coordinates=coordinates))])


@unittest.skipUnless(GEO, '需要第 7 周地理环境')
class ObstacleTests(unittest.TestCase):
    def setUp(self):
        self.grid = Terrain([[100.]*3 for _ in range(3)],
                            Affine(.001, 0, 117.9995, 0, -.001, 30.0005), 4326)
        self.points = [Point(i, 118.+x*.001, 29.999, 150., 100., 90., -90., bool(i))
                       for i, x in enumerate((.8, 1.2))]
        self.segment = closed_segment(self.points, 0, 1)
        wire = feature('LineString', [[118.001, 29.9985, 150.], [118.001, 29.9995, 150.]])
        self.wire = Obstacles(wire, self.grid)
        self.model = Model()

    def test_continuous_distance_and_degenerate_legs(self):
        a, b = (0, 0, 0), (10, 0, 0)
        self.assertAlmostEqual(segment_distance(a, b, (2, -1, 0), (2, 4, 0)), 0.)
        self.assertAlmostEqual(segment_distance(a, b, (2, -1, 3), (2, 4, 3)), 3.)
        self.assertAlmostEqual(segment_distance(a, b, (3, 4, 0), (8, 4, 0)), 4.)
        self.assertAlmostEqual(segment_distance(a, a, b, b), 10.)

    def test_obstacle_unchecked_without_data(self):
        stats, legs, _, _ = rehearse(self.segment, self.grid, 3., self.model)
        self.assertIsNone(stats['obstacle_hits'])
        self.assertEqual(legs[0]['obstacle_status'], 'unchecked')
        self.assertEqual(legs[1]['direct_obstacle_status'], 'unchecked')

    def test_wire_between_waypoints_and_preserve_photos(self):
        a, b = self.wire.coordinates(self.points)
        self.assertFalse(self.wire.hits(a, a) or self.wire.hits(b, b))
        stats, legs, _, _ = rehearse(self.segment, self.grid, 3., self.model, obstacles=self.wire)
        self.assertEqual(stats['minimum_m'], 50.)
        self.assertEqual(stats['obstacle_hits'], 2)
        self.assertEqual(legs[1]['direct_obstacle_ids'], 'test')
        detour = self.wire.detour(self.segment, self.grid, self.model, None, 120., 99)
        self.assertEqual(len(detour.points), 5)
        self.assertEqual([p for p in detour.points if p.photo], [self.points[1]])
        checked, _, _, _ = rehearse(detour, self.grid, 3., self.model, obstacles=self.wire)
        self.assertEqual(checked['obstacle_hits'], 0)
        self.assertGreater(checked['direct_obstacle_hits'], 0)
        self.assertEqual(checked['below'], 0)
        self.assertGreater(self.wire.clearance(self.wire.coordinates(detour.points)), 3.)

    def test_takeoff_and_return_vertical_collisions(self):
        p = self.points[0]
        field = Obstacles(feature('Point', [p.lon, p.lat, 100.], height_m=10.), self.grid)
        stats, _, _, _ = rehearse(self.segment, self.grid, 3., self.model, obstacles=field)
        self.assertEqual(stats['obstacle_hits'], 0)
        self.assertEqual(stats['vertical_obstacle_ids'], 'test')
        self.assertIsNone(field.detour(self.segment, self.grid, self.model, None, 120., 99))
        a, b = field.coordinates(self.points)
        self.assertTrue(field.return_hits(a, (*b[:2], 100.), None, 100.))
        high = Obstacles(feature('Point', [p.lon, p.lat, 165.], height_m=2.), self.grid)
        self.assertTrue(high.return_hits(a, (*b[:2], 100.), 200., 100.))
        self.assertFalse(high.return_hits(a, (*b[:2], 100.), 150., 100.))

    def test_endpoint_margin_contact_and_unavailable_detour(self):
        p = self.points[1]
        field = Obstacles(feature('Point', [p.lon, p.lat, 100.], height_m=46.8), self.grid)
        a, b = field.coordinates(self.points)
        self.assertTrue(field.hits(a, b))
        self.assertIsNone(field.detour(self.segment, self.grid, self.model, None, 120., 99))
        self.assertIsNone(self.wire.detour(self.segment, self.grid, self.model, None, 120., 3))
        rings = [[(0, 0), (2, 0), (2, 2), (0, 2)]]
        self.assertIsNone(self.wire.detour(self.segment, self.grid, self.model, rings, 120., 99))
        self.assertIsNone(self.wire.detour(self.segment, self.grid, self.model, None, 50., 99))

    def test_reject_invalid_data(self):
        for data in [feature('Point', [118., 30.], height_m=50.),
                     feature('LineString', [[118., 30., float('nan')], [118., 30., 170.]]),
                     feature('Point', [118., 30., 160.], height_m=-1.)]:
            with self.assertRaises(ValueError):
                Obstacles(data, self.grid)
