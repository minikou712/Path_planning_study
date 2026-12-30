"""从相同触发点生成四种返航候选，分别判定后按含降落的耗电择优。"""

from heapq import heappop, heappush
from math import ceil, dist, hypot

from week09_5.flight import RESERVE, edge_cost, inspect, outbound, return_stats
from week09_5.scene import LIMIT, MODEL, SPEED


STRATEGIES = ('fixed', 'retrace', 'terrain', 'spatial')


def fixed(world, start, home):
    z = world.origin + MODEL.rth_m
    top = (*start[:2], z)
    finish = (*home[:2], z)
    route = [start]
    if top != start:
        route.append(top)
    if top != finish:
        route.append(finish)
    return route


def terrain_return(world, start, home):
    """平面直线内按地形抬高，再用只考虑地形的最远可见点缩短折线。"""
    n = max(1, ceil(dist(start[:2], home[:2]) / 12))
    samples = [start]
    for i in range(1, n):
        x, y, z = (a + (b - a) * i / n for a, b in zip(start, home))
        ground = world.ground(x, y)
        if ground is None:
            return None
        samples.append((x, y, max(z, ground + 30.)))
    samples.append(home)
    path = [start]
    while path[-1] != home:
        for j in range(len(samples) - 1, 0, -1):
            if world.clear(path[-1], samples[j], terrain_only=True):
                path.append(samples[j])
                samples = samples[j:]
                break
        else:
            return None
    return path


def spatial_return(world, start, home):
    """沿返航弦的三个横截面构建稀疏三维可见图。用 Wh 代价与无停顿下界做 A*。"""
    if world.clear(start, home):
        return [start, home]
    dx, dy = home[0] - start[0], home[1] - start[1]
    length = hypot(dx, dy)
    if not length:
        return None
    ceiling = world.origin + 120.
    sections = [[start]]
    for f in (.25, .5, .75):
        section = []
        for lateral in (0, 10, -10, 25, -25, 60, -60, 120, -120, 180, -180):
            x = start[0] + f * dx - lateral * dy / length
            y = start[1] + f * dy + lateral * dx / length
            ground = world.ground(x, y)
            if ground is None or ground + MODEL.clearance_m > ceiling:
                continue
            low = max(ground + 28., start[2] + f * (home[2] - start[2]))
            for z in sorted({min(low, ceiling), min(low + 15, ceiling), ceiling}):
                p = (x, y, z)
                if not any(world.hits(p, p)):
                    section.append(p)
        sections.append(section)
    sections.append([home])
    queue = [(0., 0., 0, start)]
    costs, parent = {start: 0.}, {start: None}
    while queue:
        _, cost, level, p = heappop(queue)
        if cost > costs[p]:
            continue
        if p == home:
            path = []
            while p is not None:
                path.append(p)
                p = parent[p]
            return path[::-1]
        for target in range(level + 1, len(sections)):
            for q in sections[target]:
                g = cost + edge_cost(p, q)
                if g >= costs.get(q, float('inf')) or not world.clear(p, q):
                    continue
                costs[q], parent[q] = g, p
                lower_bound = MODEL.energy(dist(q, home) / SPEED, max(0., home[2] - q[2]))
                heappush(queue, (g + lower_bound, g, target, q))
    return None


def evaluate(world, nodes):
    """同时记录几何可行性和点数预算。无路径或验证失败的候选不参与电量优化。"""
    path = [node.xyz for node in nodes]
    home = path[0]
    results, checks, routes = [], [], []
    for i, (start, spent) in enumerate(zip(path, outbound(nodes, world.origin))):
        options = {'fixed': fixed(world, start, home), 'retrace': path[i::-1],
                   'terrain': terrain_return(world, start, home) if start != home else [home],
                   'spatial': spatial_return(world, start, home) if start != home else [home]}
        feasible = []
        for method, route in options.items():
            row = dict(step=i, index=nodes[i].index, strategy=method, valid=False, status='no_path')
            if route:
                if route[0] != start or route[-1][:2] != home[:2]:
                    raise ValueError('返航端点不一致')
                row.update(inspect(world, route), **return_stats(route, world.origin))
                row['total_points'] = i + len(route)
                row['status'] = 'invalid'
                if row['valid']:
                    row['status'] = 'pass' if row['total_points'] <= LIMIT else 'over_limit'
                    if row['status'] == 'pass':
                        feasible.append(row)
            results.append(row)
        best = min(feasible, key=lambda r: r['energy_wh'], default=None)
        needed = best['energy_wh'] if best else None
        checks.append(dict(step=i, index=nodes[i].index, photos=spent['photos'], spent_wh=spent['energy_wh'],
                           strategy=best['strategy'] if best else '', return_wh=needed,
                           trigger_pct=RESERVE + 100 * needed / MODEL.battery_wh if best else None,
                           required_start_pct=RESERVE + 100 * (spent['energy_wh'] + needed) / MODEL.battery_wh
                           if best else None))
        routes.append(options)
    return results, checks, routes
