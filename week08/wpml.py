"""用标准库生成 DJI Fly 和 Pilot 2 两种 WPML 1.0.2 结构。"""

from dataclasses import dataclass
from io import BytesIO
from math import isfinite
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile


KML = 'http://www.opengis.net/kml/2.2'
WPML = 'http://www.dji.com/wpmz/1.0.2'
TEMPLATE = 'wpmz/template.kml'
WAYLINES = 'wpmz/waylines.wpml'
RELATIVE = 'relativeToStartPoint'
TURN = 'toPointAndStopWithDiscontinuityCurvature'
# 机型、子型号、相机。DJI Fly 消费版样本只声明机型，不填行业相机编号。
MODELS = {'mavic3': (68, 0, None), 'm3e': (77, 0, 66), 'm3t': (77, 1, 67)}
ET.register_namespace('', KML)
ET.register_namespace('wpml', WPML)


@dataclass(frozen=True)
class Settings:
    model: str = 'mavic3'
    speed: float = 3.
    ellipsoid_offset: float | None = None
    rth_height: float = 120.

    def __post_init__(self):
        if self.model not in MODELS or not 0 < self.speed <= 15:
            raise ValueError('机型或速度无效')
        if self.pilot:
            if self.ellipsoid_offset is None or not isfinite(self.ellipsoid_offset):
                raise ValueError('行业版模板需要 --ellipsoid-offset，单位米，椭球高减去栅格高程')
            if not 20 <= self.rth_height <= 500:
                raise ValueError('行业版返航高度参数超限')

    @property
    def pilot(self):
        return self.model != 'mavic3'


def _kml(parent, name):
    return ET.SubElement(parent, f'{{{KML}}}{name}')


def _wp(parent, name, value=None):
    child = ET.SubElement(parent, f'{{{WPML}}}{name}')
    if value is not None:
        child.text = str(value)
    return child


def _config(document, settings, segment):
    config = _wp(document, 'missionConfig')
    _wp(config, 'flyToWaylineMode', 'safely')
    _wp(config, 'finishAction', 'goHome')
    _wp(config, 'exitOnRCLost', 'executeLostAction')
    _wp(config, 'executeRCLostAction', 'goBack')
    if settings.pilot:
        _wp(config, 'takeOffSecurityHeight', segment.heights[0])
    _wp(config, 'globalTransitionalSpeed', settings.speed)
    if settings.pilot:
        _wp(config, 'globalRTHHeight', settings.rth_height)
    aircraft, variant, camera = MODELS[settings.model]
    drone = _wp(config, 'droneInfo')
    _wp(drone, 'droneEnumValue', aircraft)
    _wp(drone, 'droneSubEnumValue', variant)
    if camera is not None:
        payload = _wp(config, 'payloadInfo')
        _wp(payload, 'payloadEnumValue', camera)
        _wp(payload, 'payloadPositionIndex', 0)


def _heading(parent, name, yaw):
    heading = _wp(parent, name)
    _wp(heading, 'waypointHeadingMode', 'smoothTransition')
    _wp(heading, 'waypointHeadingAngle', yaw)
    _wp(heading, 'waypointHeadingAngleEnable', 1)
    _wp(heading, 'waypointHeadingPathMode', 'followBadArc')


def _action(group, action_id, name):
    action = _wp(group, 'action')
    _wp(action, 'actionId', action_id)
    _wp(action, 'actionActuatorFunc', name)
    return _wp(action, 'actionActuatorFuncParam')


def _actions(mark, index, point, pilot):
    group = _wp(mark, 'actionGroup')
    _wp(group, 'actionGroupId', index)
    _wp(group, 'actionGroupStartIndex', index)
    _wp(group, 'actionGroupEndIndex', index)
    _wp(group, 'actionGroupMode', 'sequence')
    _wp(_wp(group, 'actionTrigger'), 'actionTriggerType', 'reachPoint')
    rotate = _action(group, 0, 'gimbalRotate')
    _wp(rotate, 'gimbalHeadingYawBase', 'north' if pilot else 'aircraft')
    _wp(rotate, 'gimbalRotateMode', 'absoluteAngle')
    _wp(rotate, 'gimbalPitchRotateEnable', 1)
    _wp(rotate, 'gimbalPitchRotateAngle', point.pitch)
    _wp(rotate, 'gimbalRollRotateEnable', 0)
    _wp(rotate, 'gimbalRollRotateAngle', 0)
    _wp(rotate, 'gimbalYawRotateEnable', 0)
    _wp(rotate, 'gimbalYawRotateAngle', 0)
    _wp(rotate, 'gimbalRotateTimeEnable', 0)
    _wp(rotate, 'gimbalRotateTime', 0)
    _wp(rotate, 'payloadPositionIndex', 0)
    if point.photo:
        photo = _action(group, 1, 'takePhoto')
        _wp(photo, 'payloadPositionIndex', 0)
        if pilot:
            _wp(photo, 'useGlobalPayloadLensIndex', 1)


def _template_folder(folder, segment, settings, actions):
    _wp(folder, 'templateType', 'waypoint')
    _wp(folder, 'templateId', 0)
    coordinates = _wp(folder, 'waylineCoordinateSysParam')
    _wp(coordinates, 'coordinateMode', 'WGS84')
    _wp(coordinates, 'heightMode', RELATIVE)
    _wp(coordinates, 'positioningType', 'GPS')
    _wp(folder, 'autoFlightSpeed', settings.speed)
    _wp(folder, 'globalHeight', segment.heights[0])
    _wp(folder, 'gimbalPitchMode', 'usePointSetting' if actions else 'manual')
    _heading(folder, 'globalWaypointHeadingParam', segment.points[0].yaw)
    _wp(folder, 'globalWaypointTurnMode', TURN)
    _wp(folder, 'globalUseStraightLine', 1)


def _placemark(folder, point, index, height, settings, template, actions):
    mark = _kml(folder, 'Placemark')
    _kml(_kml(mark, 'Point'), 'coordinates').text = f'{point.lon:.13f},{point.lat:.13f}'
    _wp(mark, 'index', index)
    if template:
        _wp(mark, 'ellipsoidHeight', round(point.altitude + settings.ellipsoid_offset, 4))
        _wp(mark, 'height', height)
        _wp(mark, 'useGlobalHeight', 0)
        _wp(mark, 'useGlobalSpeed', 0)
        _wp(mark, 'useGlobalHeadingParam', 0)
        _wp(mark, 'useGlobalTurnParam', 0)
        if actions:
            _wp(mark, 'gimbalPitchAngle', point.pitch)
    else:
        _wp(mark, 'executeHeight', height)
    _wp(mark, 'waypointSpeed', settings.speed)
    _heading(mark, 'waypointHeadingParam', point.yaw)
    turn = _wp(mark, 'waypointTurnParam')
    _wp(turn, 'waypointTurnMode', TURN)
    _wp(turn, 'waypointTurnDampingDist', 0)
    _wp(mark, 'useStraightLine', 1)
    if actions:
        _actions(mark, index, point, settings.pilot)


def _document(segment, settings, timestamp_ms, *, template, actions):
    root = ET.Element(f'{{{KML}}}kml')
    document = _kml(root, 'Document')
    if template:
        _wp(document, 'author', 'Path_planning')
        _wp(document, 'createTime', timestamp_ms)
        _wp(document, 'updateTime', timestamp_ms)
    _config(document, settings, segment)
    # DJI Fly 模板只有任务信息，实际航点在 waylines.wpml。Pilot 2 同时写可编辑模板。
    if not template or settings.pilot:
        folder = _kml(document, 'Folder')
        if template:
            _template_folder(folder, segment, settings, actions)
        else:
            _wp(folder, 'templateId', 0)
            _wp(folder, 'executeHeightMode', RELATIVE)
            _wp(folder, 'waylineId', 0)
            _wp(folder, 'autoFlightSpeed', settings.speed)
        for index, (point, height) in enumerate(zip(segment.points, segment.heights)):
            _placemark(folder, point, index, height, settings, template, actions)
        if template:
            payload = _wp(folder, 'payloadParam')
            _wp(payload, 'payloadPositionIndex', 0)
            _wp(payload, 'imageFormat', 'wide')
    ET.indent(root, space='  ')
    return ET.tostring(root, encoding='utf-8', xml_declaration=True)


def build_kmz(segment, settings, timestamp_ms, *, actions=True):
    buffer = BytesIO()
    with ZipFile(buffer, 'w', compression=ZIP_DEFLATED) as archive:
        for name in (TEMPLATE, WAYLINES):
            xml = _document(segment, settings, timestamp_ms, template=name == TEMPLATE, actions=actions)
            archive.writestr(name, xml)
    return buffer.getvalue()
