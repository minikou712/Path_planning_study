"""统一的停稳运动、连续复核、参考足迹及逐点电量决策。"""

from dataclasses import replace
from math import acos, degrees, dist, isfinite

import numpy as np

from week06_5.matched import Surface
from week09.flight import motion
from week09_5.scene import MODEL, SPEED


RESERVE = 20.
LEVELS = (100, 45, 35, 25, 20)


def inspect(world, path, *, takeoff=False):
    """空中段要求全程净空，起降只豁免本场垂直段的 25 m 门槛。"""
    end = path[-1]
    base = (*end[:2], world.origin)
    if takeoff and path[0] != end:
        raise ValueError('起降位置须闭合')
    ground = world.ground(*end[:2])
    if ground is None or abs(ground - world.origin) > .001:
        raise ValueError('模拟降落点偏离地表')
    vertical = list(world.hits(end, base))
    hits = set(vertical)
    conflicts = int(bool(vertical)) * (1 + int(takeoff))
    minimum = end[2] - ground
    unknown = below = 0
    for a, b in zip(path, path[1:]):
        objects = set(world.hits(a, b))
        hits.update(objects)
        conflicts += int(bool(objects))
        check = world.clearance(a, b)
        unknown += int(bool(check.missing))
        below += int(check.status(MODEL.clearance_m) == 'below')
        if check.minimum_m is not None:
            minimum = min(minimum, check.minimum_m)
    height = all(world.within(p) for p in path)
    ok = height and not (conflicts or below or unknown) and minimum >= MODEL.clearance_m
    return dict(valid=ok, minimum_m=minimum, below=below, unknown=unknown, height_ok=height,
                conflicts=conflicts, objects='|'.join(sorted(hits)))


def edge_time(a, b, yaw=0.):
    return motion(dist(a, b), b[2] - a[2], SPEED, yaw, MODEL)[0] + MODEL.settle_s


def edge_cost(a, b):
    return MODEL.energy(edge_time(a, b), max(0., b[2] - a[2]))


def turns(path):
    count = 0
    for a, b, c in zip(path, path[1:], path[2:]):
        dot = sum((y - x) * (z - y) for x, y, z in zip(a, b, c))
        cosine = dot / (dist(a, b) * dist(b, c))
        count += degrees(acos(max(-1., min(1., cosine)))) >= 30 - 1e-8
    return count


def outbound(nodes, origin):
    """返回各点完成动作后的累计开销，含起飞。"""
    length = climb = nodes[0].xyz[2] - origin
    elapsed = motion(length, length, MODEL.climb_mps, 0., MODEL)[0] + MODEL.settle_s
    pitch, photos = 0., 0
    rows = []
    for i, node in enumerate(nodes):
        if i:
            prev = nodes[i - 1]
            elapsed += edge_time(prev.xyz, node.xyz, node.yaw - prev.yaw)
            length += dist(prev.xyz, node.xyz)
            climb += max(0., node.xyz[2] - prev.xyz[2])
        elapsed += abs(node.pitch - pitch) / MODEL.pitch_dps + node.photo * MODEL.photo_s
        photos += int(node.photo)
        pitch = node.pitch
        rows.append(dict(distance_m=length, climb_m=climb, seconds=elapsed,
                         energy_wh=MODEL.energy(elapsed, climb), photos=photos))
    return rows


def landing(z, origin):
    height = z - origin
    return motion(height, -height, MODEL.descent_mps, 0., MODEL)[0]


def closed_stats(nodes, origin):
    route = nodes + [replace(p, photo=False) for p in nodes[-2::-1]]
    stats = outbound(route, origin)[-1]
    stats['seconds'] += landing(route[-1].xyz[2], origin)
    stats['distance_m'] += route[-1].xyz[2] - origin
    stats['energy_wh'] = MODEL.energy(stats['seconds'], stats['climb_m'])
    path = [p.xyz for p in route]
    return path, dict(points=len(route), turns=turns(path), **stats)


def return_stats(path, origin):
    """独立返航保持触发时姿态，无拍照。首点已停稳，末点垂降计时计电。"""
    elapsed = landing(path[-1][2], origin)
    length = path[-1][2] - origin
    climb = 0.
    for a, b in zip(path, path[1:]):
        elapsed += edge_time(a, b)
        length += dist(a, b)
        climb += max(0., b[2] - a[2])
    return dict(distance_m=length, climb_m=climb, seconds=elapsed, energy_wh=MODEL.energy(elapsed, climb))


class Coverage:
    """沿用第 6.5 周相机及地块网格，分母是本段原曝光并集。"""

    def __init__(self, world, reference):
        self.surface = Surface(world.terrain.z, world.width, world.height)
        self.original = self.mask(reference)
        if not self.original.any():
            raise ValueError('缺少参考曝光足迹')

    def mask(self, path):
        shots = np.array([p.xyz for p in path if p.photo]).reshape(-1, 3)
        return self.surface.mask(shots)

    def retained(self, path):
        return 100. * int((self.mask(path) & self.original).sum()) / int(self.original.sum())


def decide(checks, initial_pct):
    """继续前确认到达下一点并完成动作后仍能返航；沿途任一不可达点均禁止跨过。"""
    if not checks or not isfinite(initial_pct) or not 0 <= initial_pct <= 100:
        raise ValueError('需要有效航迹和初始电量')
    for i, check in enumerate(checks):
        need = check['required_start_pct']
        if need is None or need > initial_pct:
            if i == 0:
                return 'no_launch', None
            return ('no_return_next' if need is None else 'early_return'), i - 1
    return 'complete', len(checks) - 1
