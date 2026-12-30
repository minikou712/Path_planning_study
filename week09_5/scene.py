"""黄山原始地表、归档 CAPG 分段和有意设置的合成障碍压力场景。"""

from collections import defaultdict
from dataclasses import dataclass
from hashlib import file_digest, sha256
import json
from math import cos, dist, sin, tau
from pathlib import Path
from random import Random
from zipfile import ZipFile

import rasterio

from week04.mountain_pv_scene import Box
from week06_5.terrain import RASTER, SHA256
from week08.missions import checked_points, closed_segment, read_routes
from week08.verify import verify_kmz
from week08.wpml import Settings
from week09.flight import Model
from week09.obstacles import Barrier, segment_distance
from week09.run import ARCHIVE, BASE, SOURCE, _read_csv, _terrain


MODEL = Model()
SPEED = 3.
LIMIT = 99
BUFFERS = (1, 3, 5)
SEED = 42


@dataclass(frozen=True)
class Node:
    xyz: tuple
    index: int = -1  # 原闭环内的去程索引，新增点为 -1
    photo: bool = False
    yaw: float = 0.
    pitch: float = -90.


@dataclass
class Case:
    name: str
    record: dict
    window: dict
    path: list[Node]
    seed: int


def cases():
    metadata = json.loads(SOURCE.with_name('metadata.json').read_text(encoding='utf-8'))
    manifest = json.loads((ARCHIVE / 'manifest.json').read_text(encoding='utf-8'))
    with RASTER.open('rb') as stream:
        if file_digest(stream, 'sha256').hexdigest() != SHA256 or metadata['raster_sha256'] != SHA256:
            raise ValueError('地表文件与第 7 周不一致')
    if sha256(SOURCE.read_bytes()).hexdigest() != manifest['source_sha256']:
        raise ValueError('航点与第 8 周归档不一致')
    expected = dict(speed=SPEED, max_points=LIMIT, min_height_m=2., max_height_m=120.,
                    model='mavic3', clearance_m=MODEL.clearance_m, height_mode='relativeToStartPoint')
    if any(manifest[k] != v for k, v in expected.items()):
        raise ValueError('需使用普通版御 3 的原始仿真参数')
    windows = {w['area']: w for w in metadata['windows']}
    parts = {r['file']: r for r in _read_csv(ARCHIVE / 'segments.csv')}
    batch = [r for r in _read_csv(BASE / 'outputs/missions.csv') if r['sample'] == '0']
    if len(batch) != len(parts) or {r['file'] for r in batch} != parts.keys():
        raise ValueError('第 9 周预演清单不完整')
    groups = defaultdict(list)
    for row in batch:
        if row['sha256'] != parts[row['file']]['sha256']:
            raise ValueError('预演与归档校验值不匹配')
        if row['direct_min_m'] and int(row['photos']) >= 3:
            groups[row['area']].append(row)
    selected = []
    for area, group in sorted(groups.items()):
        worst = min(group, key=lambda r: float(r['direct_min_m']))
        selected.extend(r for r in group if r == worst or float(r['direct_min_m']) < 0)
    routes = read_routes(SOURCE)
    with ZipFile(ARCHIVE / 'segments.zip') as archive, rasterio.open(RASTER) as src:
        for number, row in enumerate(selected):
            area, name = row['area'], row['file']
            part, window = parts[name], windows[area]
            points = checked_points(routes[part['key']], MODEL.clearance_m)
            seg = closed_segment(points, int(part['first_index']), int(part['last_index']))
            data = archive.read(name)
            if sha256(data).hexdigest() != row['sha256'] or not seg.retrace:
                raise ValueError(f'{name} 需要已核验的原路折返闭环')
            verify_kmz(data, seg, Settings(speed=SPEED), actions=True)
            terrain = _terrain(src, window)
            outward = seg.points[:seg.last - seg.first + 1]
            pixels = terrain.pixels([(p.lon, p.lat) for p in outward]).tolist()
            dx = window['width_m'] / (terrain.cols - 1)
            dy = window['height_m'] / (terrain.rows - 1)
            nodes = [Node((x * dx, y * dy, seg.origin + h), i, p.photo, p.yaw, p.pitch)
                     for i, ((x, y), h, p) in enumerate(zip(pixels, seg.heights, outward))]
            if int(row['direct_index']) >= len(nodes) or sum(p.photo for p in nodes) != int(row['photos']):
                raise ValueError('原触发点或曝光数无法匹配')
            yield Case(area + '_' + Path(name).stem[-3:], row, window, nodes, SEED + number)


class World:
    """沿用第 6.5 周局部米制坐标，x 向东，y 向南，z 与 DSM 同基准。"""

    def __init__(self, terrain, window, origin, margin):
        self.terrain = terrain
        self.width, self.height = window['width_m'], window['height_m']
        self.dx = self.width / (terrain.cols - 1)
        self.dy = self.height / (terrain.rows - 1)
        self.origin, self.margin = origin, margin
        self.boxes = []
        self.barriers = []

    def ground(self, x, y):
        return self.terrain.elevation(x / self.dx, y / self.dy)

    def clearance(self, a, b):
        return self.terrain.segment((a[0] / self.dx, a[1] / self.dy, a[2]),
                                    (b[0] / self.dx, b[1] / self.dy, b[2]))

    def within(self, p):
        return self.origin + 2 <= p[2] <= self.origin + 120

    def hits(self, a, b):
        margin = self.margin + 1e-7
        for obj in self.barriers:
            limit = margin + obj.radius
            if obj.box.intersects(a, b, limit) and segment_distance(a, b, obj.a, obj.b) <= limit:
                yield obj.box.name
        for box in self.boxes:
            if box.intersects(a, b, margin):
                yield box.name

    def clear(self, a, b, *, terrain_only=False):
        if not self.within(a) or not self.within(b):
            return False
        if not terrain_only and any(self.hits(a, b)):
            return False
        return self.clearance(a, b).status(MODEL.clearance_m) == 'pass'

    def capsule(self, name, a, b, radius):
        box = Box(name, *sorted((a[0], b[0])), *sorted((a[1], b[1])), *sorted((a[2], b[2])))
        self.barriers.append(Barrier(box, a, b, radius))

    def post(self, name, x, y, top, radius):
        self.capsule(name, (x, y, self.ground(x, y)), (x, y, top), radius)


def simulate(case, terrain):
    """在航线上注入跨线冲突和不同间距的近杆情景。保护起降、折返及原触发位置。"""
    path = case.path
    world = World(terrain, case.window, float(case.record['home_m']), max(BUFFERS))
    rng = Random(case.seed)
    protected = [path[i].xyz for i in (0, -1, int(case.record['direct_index']))]

    def separated(x, y):
        return all(dist((x, y), p[:2]) > 12 for p in protected)

    legs = list(zip(path[1:-2], path[2:-1]))
    rng.shuffle(legs)
    for a, b in legs:
        x, y, z = [(u + v) / 2 for u, v in zip(a.xyz, b.xyz)]
        length = dist(a.xyz[:2], b.xyz[:2])
        if length < 8 or not separated(x, y):
            continue
        dx, dy = (b.xyz[1] - a.xyz[1]) / length, (a.xyz[0] - b.xyz[0]) / length
        ends = [(x + t * dx, y - t * dy, z + 2) for t in (-16, 16)]
        if any(world.ground(u, v) is None or not separated(u, v) or world.ground(u, v) >= z
               for u, v, _ in ends):
            continue
        for i, end in enumerate(ends):
            world.post(f'tower_{i}', *end, .8)
            world.capsule('cable', end, (x, y, z), .12)
        if all(not any(world.hits(p, p)) for p in protected):
            break
        world.barriers.clear()
    else:
        raise ValueError(f'{case.name} 缺少可设置跨线情景的航段')

    shots = [p.xyz for p in path[1:-1] if p.photo and dist(p.xyz[:2], (x, y)) > 35]
    rng.shuffle(shots)
    gap = (2.5, 4.5, 7.)[case.seed % 3]
    for px, py, pz in shots:
        angle = rng.random() * tau
        u, v = px + (gap + 1) * cos(angle), py + (gap + 1) * sin(angle)
        ground = world.ground(u, v)
        if ground is not None and ground < pz and separated(u, v):
            world.post('pole', u, v, pz + 2., 1.)
            break
    else:
        raise ValueError(f'{case.name} 缺少近杆情景')

    for i in range(14):
        for _ in range(100):
            px, py, _ = rng.choice(path).xyz
            u, v = px + rng.uniform(-36, 36), py + rng.uniform(-36, 36)
            ground = world.ground(u, v)
            if ground is not None and separated(u, v) and 9 < u < world.width - 9 and 9 < v < world.height - 9:
                break
        else:
            raise ValueError('障碍物放置越界')
        if i < 8:
            world.post(f'tree_{i}', u, v, ground + rng.uniform(15, 35), rng.uniform(2, 4))
        else:
            name, half, height = ('building', 6, 20) if i < 10 else ('pv', 2, 4)
            world.boxes.append(Box(f'{name}_{i}', u - 8, u + 8, v - half, v + half, ground, ground + height))
    return world
