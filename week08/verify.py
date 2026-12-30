"""读取 KMZ 中实际写出的 XML，核验与源航点的一致性，也可摘要查看设备样件。"""

from collections import Counter
from io import BytesIO
from math import isclose
from xml.etree import ElementTree as ET
from zipfile import ZipFile

from week08.wpml import KML, MODELS, RELATIVE, TEMPLATE, TURN, WAYLINES, WPML


NS = {'k': KML, 'w': WPML}


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _matches(node, path, expected):
    elements = node.findall(path, NS)
    _require(len(elements) == 1, f'应有且仅有一个 {path}')
    value = elements[0].text
    if isinstance(expected, float):
        valid = value is not None and isclose(float(value), expected, abs_tol=1e-8, rel_tol=0)
    else:
        valid = value == str(expected)
    _require(valid, f'{path}: {value} 与期望 {expected} 不符')


def _verify_actions(mark, index, point, actions):
    groups = mark.findall('w:actionGroup', NS)
    _require(len(groups) == int(actions), f'航点 {index} 动作组数量异常')
    if not actions:
        return
    group = groups[0]
    for field in ('actionGroupId', 'actionGroupStartIndex', 'actionGroupEndIndex'):
        _matches(group, 'w:' + field, index)
    _matches(group, 'w:actionGroupMode', 'sequence')
    _matches(group, 'w:actionTrigger/w:actionTriggerType', 'reachPoint')
    commands = group.findall('w:action', NS)
    expected = ['gimbalRotate', 'takePhoto'] if point.photo else ['gimbalRotate']
    _require(len(commands) == len(expected), f'航点 {index} 动作数量异常')
    for number, name in enumerate(expected):
        _matches(commands[number], 'w:actionId', number)
        _matches(commands[number], 'w:actionActuatorFunc', name)
        _matches(commands[number], 'w:actionActuatorFuncParam/w:payloadPositionIndex', 0)
    _matches(commands[0], 'w:actionActuatorFuncParam/w:gimbalPitchRotateEnable', 1)
    _matches(commands[0], 'w:actionActuatorFuncParam/w:gimbalPitchRotateAngle', point.pitch)


def _verify_document(xml, segment, settings, template, actions):
    root = ET.fromstring(xml)
    _require(root.tag == f'{{{KML}}}kml', 'KML 命名空间不匹配')
    documents = root.findall('k:Document', NS)
    _require(len(documents) == 1, 'Document 数量异常')
    doc = documents[0]
    aircraft, variant, camera = MODELS[settings.model]
    _matches(doc, 'w:missionConfig/w:droneInfo/w:droneEnumValue', aircraft)
    _matches(doc, 'w:missionConfig/w:droneInfo/w:droneSubEnumValue', variant)
    _matches(doc, 'w:missionConfig/w:finishAction', 'goHome')
    _matches(doc, 'w:missionConfig/w:exitOnRCLost', 'executeLostAction')
    _matches(doc, 'w:missionConfig/w:executeRCLostAction', 'goBack')
    if settings.pilot:
        _matches(doc, 'w:missionConfig/w:payloadInfo/w:payloadEnumValue', camera)
        _matches(doc, 'w:missionConfig/w:globalRTHHeight', settings.rth_height)
    folders = doc.findall('k:Folder', NS)
    if template and not settings.pilot:
        _require(not folders, 'DJI Fly 模板应只包含任务信息')
        return
    _require(len(folders) == 1, 'Folder 数量异常')
    folder = folders[0]
    _matches(folder, 'w:templateId', 0)
    _matches(folder, 'w:autoFlightSpeed', settings.speed)
    if template:
        _matches(folder, 'w:templateType', 'waypoint')
        _matches(folder, 'w:waylineCoordinateSysParam/w:coordinateMode', 'WGS84')
        _matches(folder, 'w:waylineCoordinateSysParam/w:heightMode', RELATIVE)
    else:
        _matches(folder, 'w:waylineId', 0)
        _matches(folder, 'w:executeHeightMode', RELATIVE)
    marks = folder.findall('k:Placemark', NS)
    _require(len(marks) == len(segment.points), '航点数不匹配')
    for i, (mark, point) in enumerate(zip(marks, segment.points)):
        _matches(mark, 'w:index', i)
        coords = mark.findtext('k:Point/k:coordinates', '', NS).strip().split(',')
        _require(len(coords) == 2 and abs(float(coords[0])-point.lon) < 1e-11 and
                 abs(float(coords[1])-point.lat) < 1e-11, f'航点 {i} 坐标不符')
        _matches(mark, 'w:height' if template else 'w:executeHeight', point.altitude - segment.origin)
        if template:
            _matches(mark, 'w:useGlobalHeight', 0)
            _matches(mark, 'w:ellipsoidHeight', round(point.altitude + settings.ellipsoid_offset, 4))
            if actions:
                _matches(mark, 'w:gimbalPitchAngle', point.pitch)
        _matches(mark, 'w:waypointSpeed', settings.speed)
        _matches(mark, 'w:waypointHeadingParam/w:waypointHeadingMode', 'smoothTransition')
        _matches(mark, 'w:waypointHeadingParam/w:waypointHeadingAngle', point.yaw)
        _matches(mark, 'w:waypointTurnParam/w:waypointTurnMode', TURN)
        _matches(mark, 'w:useStraightLine', 1)
        _verify_actions(mark, i, point, actions)


def verify_kmz(data, segment, settings, *, actions=True):
    _require(segment.points[0].position == segment.points[-1].position, '导出回路未闭合')
    with ZipFile(BytesIO(data)) as archive:
        _require(sorted(archive.namelist()) == sorted((TEMPLATE, WAYLINES)), 'KMZ 目录错误')
        for name in (TEMPLATE, WAYLINES):
            _verify_document(archive.read(name), segment, settings, name == TEMPLATE, actions)


def inspect_kmz(path):
    """读取不同 WPML 版本的机型和高度模式，供设备对照。只读，不解压到磁盘。"""
    result = {}
    with ZipFile(path) as archive:
        for name in (TEMPLATE, WAYLINES):
            if name not in archive.namelist():
                raise ValueError(f'缺少 {name}')
            root = ET.fromstring(archive.read(name))
            config = root.find('.//{*}missionConfig')
            _require(config is not None, f'{name} 缺少 missionConfig')
            fields = ('droneEnumValue', 'droneSubEnumValue', 'payloadEnumValue', 'heightMode',
                      'executeHeightMode', 'finishAction', 'executeRCLostAction')
            entry = {field: root.findtext('.//{*}' + field) for field in fields}
            actions = [e.text for e in root.iterfind('.//{*}actionActuatorFunc')]
            heights = [float(e.text) for e in root.iterfind('.//{*}executeHeight')]
            entry.update(namespace=config.tag[1:].split('}')[0],
                         points=len(root.findall('.//{*}Placemark')),
                         actions=dict(Counter(actions)),
                         height_range=[min(heights), max(heights)] if heights else None)
            result[name] = entry
    return result
