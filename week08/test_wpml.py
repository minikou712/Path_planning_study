"""验证闭环、照片归属、两种 WPML 布局和第 7 周输入的失效情况。"""

from dataclasses import replace
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree as ET
from zipfile import ZipFile

from week08.missions import Point, checked_points, read_routes, split_route
from week08.verify import NS, inspect_kmz, verify_kmz
from week08.wpml import TEMPLATE, WAYLINES, Settings, build_kmz


SOURCE = Path(__file__).resolve().parents[1] / 'week07' / 'outputs'


def loop():
    first = Point(0, 118.1, 30.1, 550., 500., 45., -90., False)
    middle = [Point(i, 118.1 + i / 10000, 30.1, 550. + i, 500. + i, -11.5, -61.2, True)
              for i in range(1, 6)]
    return [first, *middle, replace(first, index=6, yaw=-90.)]


class SplitTests(unittest.TestCase):
    def test_overlap_is_not_photographed_twice(self):
        parts = split_route(loop(), max_points=5)
        self.assertEqual([(p.first, p.last) for p in parts], [(0, 2), (2, 4), (4, 6)])
        self.assertEqual([p.index for p in parts[1].points], [2, 3, 4, 3, 2])
        self.assertEqual([p.index for part in parts for p in part.points if p.photo], [1, 2, 3, 4, 5])
        self.assertEqual(parts[1].heights, [50., 51., 52., 51., 50.])

    def test_change_of_simulated_origin_preserves_absolute_heights(self):
        parts = split_route(loop(), max_height=52.)
        self.assertEqual(len(parts), 3)
        for part in parts:
            self.assertLessEqual(max(part.heights), 52.)
            self.assertEqual([part.origin + h for h in part.heights], [p.altitude for p in part.points])
        with self.assertRaises(ValueError):
            split_route(loop(), max_height=50.)

    def test_real_missing_and_failed_return_are_rejected(self):
        gap = read_routes(SOURCE / 'waypoints.csv', 'matched_low_04_98_capg')
        demo = read_routes(SOURCE / 'inspection' / 'waypoints.csv')
        with self.assertRaisesRegex(ValueError, 'unknown'):
            checked_points(next(iter(gap.values())), 25.)
        with self.assertRaisesRegex(ValueError, 'below'):
            checked_points(demo['inspection'], 25.)

    def test_source_validation(self):
        rows = read_routes(SOURCE / 'waypoints.csv', 'matched_minimal_02_98_capg')['matched_minimal_02_98_capg']
        self.assertEqual(len(checked_points(rows, 25.)), len(rows))
        for field, value in [('yaw_deg', 'nan'), ('gimbal_pitch_deg', ''), ('index', '2'),
                             ('surface_m', '0'), ('next_min_known_m', '12'), ('exposure', '2')]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                checked_points([{**rows[0], field: value}, *rows[1:]], 25.)
        with self.assertRaises(ValueError):
            checked_points(rows[:-1], 25.)


class WPMLTests(unittest.TestCase):
    def setUp(self):
        self.route, = split_route(loop())
        self.assertFalse(self.route.retrace)
        self.settings = Settings()

    def test_minimal_no_actions(self):
        data = build_kmz(self.route, self.settings, 1, actions=False)
        verify_kmz(data, self.route, self.settings, actions=False)
        with ZipFile(BytesIO(data)) as archive:
            self.assertNotIn(b'actionGroup', archive.read(WAYLINES))

    def test_fly_coordinates_relative_heights_and_camera(self):
        data = build_kmz(self.route, self.settings, 1)
        verify_kmz(data, self.route, self.settings)
        with ZipFile(BytesIO(data)) as archive:
            self.assertEqual(set(archive.namelist()), {'wpmz/template.kml', 'wpmz/waylines.wpml'})
            self.assertNotIn(b'<Folder>', archive.read(TEMPLATE))
            xml = ET.fromstring(archive.read(WAYLINES))
        self.assertEqual(xml.findtext('.//w:droneEnumValue', namespaces=NS), '68')
        self.assertEqual(xml.findtext('.//w:executeHeightMode', namespaces=NS), 'relativeToStartPoint')
        mark = xml.findall('.//k:Placemark', NS)[1]
        self.assertEqual(mark.findtext('w:executeHeight', namespaces=NS), '51.0')
        self.assertEqual(mark.findtext('.//w:gimbalPitchRotateAngle', namespaces=NS), '-61.2')
        self.assertEqual([e.text for e in mark.findall('.//w:actionActuatorFunc', NS)],
                         ['gimbalRotate', 'takePhoto'])
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'sample.kmz'
            path.write_bytes(data)
            self.assertEqual(inspect_kmz(path)[WAYLINES]['actions'], {'gimbalRotate': 7, 'takePhoto': 5})

    def test_pilot_requires_datum_and_matching_camera(self):
        with self.assertRaises(ValueError):
            Settings('m3e')
        for model, sub, camera in [('m3e', '0', '66'), ('m3t', '1', '67')]:
            with self.subTest(model=model):
                settings = Settings(model, ellipsoid_offset=9.5)
                data = build_kmz(self.route, settings, 1)
                verify_kmz(data, self.route, settings)
                with ZipFile(BytesIO(data)) as archive:
                    xml = ET.fromstring(archive.read(TEMPLATE))
                for field, value in [('droneEnumValue', '77'), ('droneSubEnumValue', sub),
                                     ('payloadEnumValue', camera), ('heightMode', 'relativeToStartPoint'),
                                     ('ellipsoidHeight', '559.5'), ('height', '50.0')]:
                    self.assertEqual(xml.findtext('.//w:' + field, namespaces=NS), value)

    def test_corrupt_execution_height_is_detected(self):
        data = build_kmz(self.route, self.settings, 1)
        altered = BytesIO()
        with ZipFile(BytesIO(data)) as source, ZipFile(altered, 'w') as dest:
            dest.writestr(TEMPLATE, source.read(TEMPLATE))
            dest.writestr(WAYLINES, source.read(WAYLINES).replace(b'executeHeight>50.0', b'executeHeight>550.0'))
        with self.assertRaisesRegex(ValueError, 'executeHeight'):
            verify_kmz(altered.getvalue(), self.route, self.settings)
