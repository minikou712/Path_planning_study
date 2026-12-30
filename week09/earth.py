"""Google Earth 专用 KML。以当地地表为零点显示第 7 周地表模型上的离地高度。"""

from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

from week08.wpml import KML


def _node(parent, name, value=None):
    element = ET.SubElement(parent, f'{{{KML}}}{name}')
    if value is not None:
        element.text = str(value)
    return element


class EarthPreview:
    def __init__(self):
        self.root = ET.Element(f'{{{KML}}}kml')
        self.document = _node(self.root, 'Document')
        _node(self.document, 'name', '黄山 · 御 3 离线预览')
        _node(self.document, 'description', '离地高度叠加 Google Earth 地形，仅供位置与形状对照。')
        self.folders = {}
        for name, color in [('planned', 'ff95b40a'), ('review', 'ff244bdb')]:
            style = _node(self.document, 'Style')
            style.set('id', name)
            line = _node(style, 'LineStyle')
            _node(line, 'color', color)
            _node(line, 'width', 4)

    def add(self, area, name, segment, summary, agl, *, sample=False):
        if any(h is None for h in agl):
            raise ValueError('预览点缺少地表高程')
        if area not in self.folders:
            folder = _node(self.document, 'Folder')
            _node(folder, 'name', area)
            self.folders[area] = folder
        folder = self.folders[area]
        mark = _node(folder, 'Placemark')
        _node(mark, 'name', name)
        _node(mark, 'visibility', int(name == 'camera.kmz'))
        _node(mark, 'description', f"模拟任务 {summary['duration_s']:.1f} 秒，拍照 {summary['photos']} 次。"
              f"提前直线返航低于阈值的触发点 {summary['direct_below']} 个。")
        review = any(summary[k] for k in ('below', 'unknown', 'direct_below', 'direct_unknown',
                                           'zone_hits', 'direct_zone_hits', 'obstacle_hits',
                                           'direct_obstacle_hits', 'vertical_obstacle_ids'))
        _node(mark, 'styleUrl', '#review' if review else '#planned')
        path = _node(mark, 'LineString')
        _node(path, 'altitudeMode', 'relativeToGround')
        coordinates = [f'{p.lon:.12f},{p.lat:.12f},{h:.4f}' for p, h in zip(segment.points, agl)]
        start = segment.points[0]
        ground = f'{start.lon:.12f},{start.lat:.12f},0'
        _node(path, 'coordinates', ' '.join([ground, *coordinates, ground]))
        if sample:
            for i, (p, coordinate) in enumerate(zip(segment.points, coordinates)):
                if not i or (p.photo and summary['photos']):
                    pin = _node(folder, 'Placemark')
                    _node(pin, 'name', f'{name} · 拍照 {i}' if i else f'{name} · 模拟起飞点')
                    _node(pin, 'visibility', int(name == 'camera.kmz'))
                    point = _node(pin, 'Point')
                    _node(point, 'altitudeMode', 'relativeToGround')
                    _node(point, 'coordinates', coordinate if i else ground)

    def save(self, path):
        with ZipFile(path, 'w', ZIP_DEFLATED) as archive:
            archive.writestr('doc.kml', ET.tostring(self.root, encoding='utf-8', xml_declaration=True))
