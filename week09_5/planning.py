"""冲突段局部规划。各方法用同一连续边检测器，固定曝光位置受阻时显式记录漏拍。"""

from heapq import heappop, heappush
from math import dist, hypot

from week01.astar3d.animate_astar3d import STEPS
from week02.benchmark3d.rrt_star3d import search_space
from week09_5.scene import Node


METHODS = ('direct', 'vertical', 'horizontal', 'astar', 'theta', 'rrt')
STEP = 3.
MAX_EXPANSIONS = 1600
RRT_ITERATIONS = 320


def grid_search(world, start, goal, theta):
    """以起点为格网原点，末端邻域连接精确目标。Theta* 额外尝试祖父视线。"""
    queue = [(dist(start, goal), 0., start)]
    parents = {start: None}
    costs = {start: 0.}
    closed = set()
    while queue and len(closed) < MAX_EXPANSIONS:
        _, cost, p = heappop(queue)
        if p in closed or cost > costs[p]:
            continue
        if p == goal:
            path = []
            while p is not None:
                path.append(p)
                p = parents[p]
            return path[::-1]
        closed.add(p)
        # 由整数格址重建坐标，避免反向走一步出现不同浮点键。
        cell = [round((x - s) / STEP) for x, s in zip(p, start)]
        neighbors = [tuple(s + (n + d) * STEP for s, n, d in zip(start, cell, shift))
                     for shift in STEPS]
        if dist(p, goal) <= STEP * 1.75:
            neighbors.append(goal)
        for q in neighbors:
            if q in closed or not world.clear(p, q):
                continue
            source = p
            if theta and parents[p] is not None and world.clear(parents[p], q):
                source = parents[p]
            g = costs[source] + dist(source, q)
            if g < costs.get(q, float('inf')):
                parents[q], costs[q] = source, g
                heappush(queue, (g + dist(q, goal), g, q))
    return None


def detour(world, a, b, method, seed):
    if world.clear(a, b):
        return [a, b]
    if method in ('astar', 'theta'):
        return grid_search(world, a, b, method == 'theta')
    if method == 'rrt':
        limits = [(min(u, v) - 20, max(u, v) + 20) for u, v in zip(a, b)]

        def sample(rng):
            return tuple(rng.uniform(low, high) for low, high in limits)

        return search_space(a, b, world.clear, sample, seed=seed, max_iter=RRT_ITERATIONS,
                            step_size=4., goal_sample_rate=.15, rewire_radius=8., goal_tolerance=6.).path
    if method == 'vertical':
        # 两端同幅上移，中段保留原始坡度。
        offsets = [(0., 0., h) for h in range(1, 41)]
    elif method == 'horizontal':
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = hypot(dx, dy)
        if not length:
            return None
        offsets = [(-dy * t / length, dx * t / length, 0.)
                   for h in range(1, 41) for t in (h, -h)]
    else:
        raise ValueError(method)
    for offset in offsets:
        u, v = (tuple(x + d for x, d in zip(p, offset)) for p in (a, b))
        if world.clear(a, u) and world.clear(u, v) and world.clear(v, b):
            return [a, u, v, b]
    return None


def plan(world, case, method):
    """返回去程、跳过的原索引和失败原因。直接飞行保留所有原动作供反事实对照。"""
    if method == 'direct':
        return case.path, [], ''
    fixed = {0, int(case.record['direct_index']), len(case.path) - 1}
    path, omitted = [], []
    for p in case.path:
        if any(world.hits(p.xyz, p.xyz)):
            if p.index in fixed:
                return None, omitted, 'fixed_blocked'
            omitted.append(p.index)
            continue
        if path:
            prev = path[-1]
            link = detour(world, prev.xyz, p.xyz, method, case.seed * 1000 + p.index)
            if not link:
                return None, omitted, 'no_path'
            for xyz in link[1:-1]:
                path.append(Node(xyz, yaw=prev.yaw, pitch=prev.pitch))
        path.append(p)
    return path, omitted, ''
