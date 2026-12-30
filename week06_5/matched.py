"""三种覆盖目标下重规划。全组以相同的实际离地高度足迹核验扫描曝光。"""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import importlib
import json
from math import ceil, sqrt
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
from scipy.ndimage import map_coordinates, uniform_filter
from scipy.spatial.distance import cdist

from week06_5.reference import init_worker
from week06_5.terrain import AREAS, OUTPUT, SOURCE, check_source


CACHE = SOURCE.parent / 'matched'
TARGETS = (97, 98, 99)
PRIMARY = ('grid', 'adaptive', 'capg')
TOLERANCE = {'capg': 5., 'q1': 1., 'q10': 10., 'unquantized': 0., 'bilinear': 0., 'smooth': 5.}
VARIANTS = tuple(key for key in TOLERANCE if key != 'capg')
AGL = 50.
FOV = (60., 45.)
HALF_SWATH = np.tan(np.deg2rad(FOV) / 2)
GRID_STEP = 2.
TRANSFER_STEP = 10.


class Surface:
    def __init__(self, dem, width, height):
        self.dem = dem
        self.size = np.array([width, height])
        self.scale = (np.array(dem.shape[::-1]) - 1) / self.size
        nx, ny = np.ceil(self.size / GRID_STEP).astype(int)
        self.x = (np.arange(nx) + .5) * width / nx
        self.y = (np.arange(ny) + .5) * height / ny
        self.depot = np.array([0., 0., dem[0, 0] + AGL])

    def elevation(self, xy):
        ij = (xy * self.scale)[..., ::-1]
        return map_coordinates(self.dem, np.moveaxis(ij, -1, 0), order=1, mode='nearest')

    def drape(self, xy):
        return np.column_stack((xy, self.elevation(xy) + AGL))

    def bounds(self, shots):
        xy = shots[:, :2]
        agl = shots[:, 2] - self.elevation(xy)
        if np.any(agl <= 0):
            raise ValueError('曝光点低于地表')
        half = agl[:, None] * HALF_SWATH
        lower, upper = xy - half, xy + half
        return np.column_stack((self.y.searchsorted(lower[:, 1]), self.y.searchsorted(upper[:, 1], 'right'),
                                self.x.searchsorted(lower[:, 0]), self.x.searchsorted(upper[:, 0], 'right')))

    def mask(self, shots):
        covered = np.zeros((len(self.y), len(self.x)), dtype=bool)
        for top, bottom, left, right in self.bounds(shots):
            covered[top:bottom, left:right] = True
        return covered


def join_scans(surface, scans):
    """扫描、转场、返航全程计能耗。转场按至多 10 m 的间距仿地，不开相机。"""
    previous = surface.depot
    chunks = [previous[None, :]]
    exposures = []
    count = 1
    for line in [*scans, surface.depot[None, :]]:
        distance = np.linalg.norm(line[0, :2] - previous[:2])
        steps = max(1, ceil(distance / TRANSFER_STEP))
        if steps > 1:
            intermediate = np.linspace(previous[:2], line[0, :2], steps + 1)[1:-1]
            chunks.append(surface.drape(intermediate))
            count += len(intermediate)
        chunks.append(line)
        exposures.extend(range(count, count + len(line)))
        count += len(line)
        previous = line[-1]
    return np.vstack(chunks), np.array(exposures[:-1], dtype=np.int32)


def ordered_indices(cost, pairs=()):
    """固定搜索策略，避免用每次运行的时钟决定停止位置。方向对必须恰选一个。"""
    manager = pywrapcp.RoutingIndexManager(len(cost), 1, 0)
    routing = pywrapcp.RoutingModel(manager)
    for first, second in pairs:
        routing.AddDisjunction([manager.NodeToIndex(first), manager.NodeToIndex(second)], -1, 1)
    matrix = np.rint(cost * 100).astype(np.int64).tolist()
    routing.SetArcCostEvaluatorOfAllVehicles(routing.RegisterTransitMatrix(matrix))
    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    params.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GREEDY_DESCENT
    answer = routing.SolveWithParameters(params)
    if not answer:
        raise RuntimeError('ATSP 无解')
    order = []
    index = routing.Start(0)
    while not routing.IsEnd(index):
        index = answer.Value(routing.NextVar(index))
        if not routing.IsEnd(index):
            order.append(manager.IndexToNode(index))
    return order


def connection_costs(model, starts, ends):
    """按公开模型的两点能耗构造有向代价（J），转弯与沿途起伏在整条航线复算。"""
    horizontal = cdist(ends[:, :2], starts[:, :2])
    dz = starts[None, :, 2] - ends[:, None, 2]
    level = model.calculate_P_d_xy(model.v_xy) / model.v_xy
    ascent = model.calculate_P_d_z_asc(model.v_z_asc) / model.v_z_asc
    descent = model.calculate_P_d_z_desc(model.v_z_desc) / model.v_z_desc
    return level * horizontal + ascent * np.maximum(dz, 0) + descent * np.maximum(-dz, 0)


def grid_plan(surface, target, method, model):
    # 以相同的居中矩形为目标，首末曝光点各向内缩半幅。按目标重算边界和间距。
    shape = np.array([len(surface.x), len(surface.y)])
    nx = ceil(shape[0] * sqrt(target / 100))
    ny = ceil(shape.prod() * target / (100 * nx))
    margin = (shape - [nx, ny]) // 2
    cell = surface.size / shape
    swath = 2 * AGL * HALF_SWATH
    start = margin * cell + swath / 2
    end = (margin + [nx, ny]) * cell - swath / 2
    spacing = .7 * (swath.mean() if method == 'grid' else swath)
    counts = np.ceil((end - start) / spacing).astype(int) + 1
    coords = [np.linspace(lo, hi, n) for lo, hi, n in zip(start, end, counts)]
    xy = np.stack(np.meshgrid(*coords), axis=-1)
    points = surface.drape(xy.reshape(-1, 2))
    if method == 'grid':
        nodes = np.vstack((surface.depot, points))
        order = ordered_indices(connection_costs(model, nodes, nodes))
        return join_scans(surface, [nodes[i:i+1] for i in order])

    table = points.reshape(*xy.shape[:2], 3)
    candidates = []
    for strips in (table, table.transpose(1, 0, 2)):
        zigzag = strips.copy()
        zigzag[1::2] = strips[1::2, ::-1]
        candidates.append(join_scans(surface, list(zigzag.reshape(-1, 1, 3))))
    return min(candidates, key=lambda item: model.calculate_path_energy(item[0])['E_total'])


def grow(area, target, method):
    """独立运行公开基元生长程序，每次使用脚本自带的种子 42。"""
    module = 'contour_path_generator' + ('_no_quantization' if TOLERANCE[method] == 0 else '')
    generator = importlib.import_module(module)
    generator.DEFAULT_TARGET_COVERAGE = float(target)
    generator.EFFECTIVE_DELTA_Z_TOL = TOLERANCE[method]
    with TemporaryDirectory() as tmp, open(os.devnull, 'w', encoding='utf-8') as sink:
        with redirect_stdout(sink):
            generator.process_single_task_area(area, AREAS, tmp, None)
        lines = [np.load(file) for file in sorted((Path(tmp) / area).glob('primitive_*.npy'))]
    if not lines:
        raise ValueError(f'{area} 未生成等高线')
    for line in lines:
        line[:, 2] += AGL
        if method == 'smooth':
            line[1:-1, :2] = (line[:-2, :2] + 2 * line[1:-1, :2] + line[2:, :2]) / 4
    return lines


def match_target(surface, lines, target):
    """按有效曝光截断最后一条基元，若仍欠覆盖，在漏扫最密集处增配曝光。"""
    mask = np.zeros((len(surface.y), len(surface.x)), dtype=bool)
    required = ceil(mask.size * target / 100)
    covered = 0
    scans = []
    for line in lines:
        for i, (top, bottom, left, right) in enumerate(surface.bounds(line)):
            region = mask[top:bottom, left:right]
            covered += region.size - np.count_nonzero(region)
            region[:] = True
            if covered >= required:
                return [*scans, line[:i + 1]], 0
        scans.append(line)
    extra = 0
    half = np.floor(AGL * HALF_SWATH * np.array(mask.shape[::-1]) / surface.size).astype(int)
    while covered < required:
        gain = uniform_filter((~mask).astype(float), size=2 * half[::-1] + 1, mode='constant')
        i, j = np.unravel_index(gain.argmax(), mask.shape)
        shot = surface.drape(np.array([[surface.x[j], surface.y[i]]]))
        mask |= surface.mask(shot)
        if mask.sum() <= covered:
            raise RuntimeError('补扫未增加覆盖')
        covered = mask.sum()
        scans.append(shot)
        extra += 1
    return scans, extra


def contour_plan(area, surface, target, method, model):
    lines = grow(area, target, method)
    if method == 'bilinear':
        # 与去量化组共用原始 XY，唯一变化是扫描点从最近格点取高改为双线性取高。
        lines = [surface.drape(line[:, :2]) for line in lines]
    scans, extra = match_target(surface, lines, target)
    choices = [surface.depot[None, :]]
    owner = [-1]
    pairs = []
    for i, scan in enumerate(scans):
        choices.append(scan)
        owner.append(i)
        if len(scan) > 1:
            pairs.append((len(choices) - 1, len(choices)))
            choices.append(scan[::-1])
            owner.append(i)
    cost = connection_costs(model, np.array([s[0] for s in choices]), np.array([s[-1] for s in choices]))
    cost += np.array([model.calculate_path_energy(s)['E_total'] for s in choices])
    np.fill_diagonal(cost, 0.)
    order = ordered_indices(cost, pairs)
    if sorted(owner[i] for i in order) != list(range(len(scans))):
        raise RuntimeError('扫描基元有重复或遗漏')
    path, exposures = join_scans(surface, [choices[i] for i in order])
    return path, exposures, len(scans) - extra, extra


def run_area(item, resume=False):
    from uav_energy_model import UAVEnergyModel

    model = UAVEnergyModel()
    area = item['area']
    surface = Surface(np.load(AREAS / f'{area}_dem.npy'), item['width_m'], item['height_m'])
    for target in TARGETS:
        variants = VARIANTS if target == 98 else ()
        for method in (*PRIMARY, *variants):
            dest = CACHE / f'{area}_{target}_{method}.npz'
            if resume and dest.exists():
                continue
            start = perf_counter()
            if method in ('grid', 'adaptive'):
                path, shots = grid_plan(surface, target, method, model)
                count = extra = 0
            else:
                path, shots, count, extra = contour_plan(area, surface, target, method, model)
            elapsed = perf_counter() - start
            pct = 100 * surface.mask(path[shots]).mean()
            if pct < target or not np.array_equal(path[0], path[-1]):
                raise ValueError(f'{area} {method} {target} 覆盖或闭合未通过 {pct}')
            saved = dest.with_suffix('.partial.npz')
            np.savez_compressed(saved, path=path, shots=shots, seconds=elapsed, primitives=count,
                                extra=extra, coverage_pct=pct)
            saved.replace(dest)
    return area


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers', type=int, default=7)
    parser.add_argument('--resume', action='store_true', help='只补跑同一设置下缺失的组合')
    args = parser.parse_args()
    check_source()
    CACHE.mkdir(exist_ok=True)
    areas = json.loads((OUTPUT / 'areas.json').read_text())['areas']
    with ProcessPoolExecutor(args.workers, initializer=init_worker) as pool:
        for job in as_completed([pool.submit(run_area, item, args.resume) for item in reversed(areas)]):
            print(job.result(), flush=True)


if __name__ == '__main__':
    main()
