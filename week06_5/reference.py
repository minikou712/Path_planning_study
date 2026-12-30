"""直接调用上游五组算法，另做仅改网格水平视场的单因素对照。"""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import importlib
import json
import os
from pathlib import Path
import runpy
import sys
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np

from week06_5.terrain import AREAS, OUTPUT, SOURCE, check_source


METHODS = ('capg', 'grid', 'adaptive', 'greedy', 'unquantized', 'grid60')
CACHE = SOURCE.parent / 'reference'


def init_worker():
    os.environ['MPLBACKEND'] = 'Agg'
    sys.path.insert(0, str(SOURCE))
    # 两个基线模块在导入时读取 argv。仅影响池内工作进程。
    sys.argv = ['huangshan', '--no-visualization']


def run_original(area, method, work):
    from uav_energy_model import UAVEnergyModel

    if method in ('grid', 'grid60', 'adaptive'):
        name = 'grid_lawn_mower_planning' if method == 'adaptive' else 'square_grid_tsp_planning'
        if method == 'grid60':
            # 上游将 FOV 写死在局部变量中。在临时副本里只改这一行，保留原生时限与覆盖判定。
            source = (SOURCE / f'{name}.py').read_text(encoding='utf-8')
            old = 'horizontal_fov = 90.0'
            if source.count(old) != 1:
                raise ValueError('网格 FOV 参数位置不匹配')
            script = work / 'grid60.py'
            script.write_text(source.replace(old, 'horizontal_fov = 60.0'), encoding='utf-8')
            process = runpy.run_path(str(script))['process_single_task_area']
        else:
            process = importlib.import_module(name).process_single_task_area
        start = perf_counter()
        process(area, AREAS, work)
        return perf_counter() - start, 0

    suffix = '_no_quantization' if method == 'unquantized' else ''
    generator = importlib.import_module('contour_path_generator' + suffix)
    planner = importlib.import_module('primitive_tsp_planner_greedy' if method == 'greedy' else 'primitive_tsp_planner')
    start = perf_counter()
    generator.process_single_task_area(area, AREAS, work / 'primitives', None)
    primitives = planner.load_path_primitives(area, work / 'primitives')
    if not primitives:
        raise RuntimeError(f'无基元 {area} {method}')
    # 原作者先对角置 inf 再转整数并覆盖对角，避免此处的转换警告。
    with np.errstate(invalid='ignore'):
        planner.process_task_area(area, AREAS, work / 'primitives', work, UAVEnergyModel())
    return perf_counter() - start, len(primitives)


def run_job(area, method):
    dest = CACHE / f'{area}_{method}.npz'
    with TemporaryDirectory() as tmp, open(os.devnull, 'w', encoding='utf-8') as sink:
        work = Path(tmp)
        with redirect_stdout(sink):
            seconds, primitives = run_original(area, method, work)
        path = np.load(work / area / 'complete_path.npy')
        coverage = np.load(work / area / 'coverage_mask.npy').mean() * 100
        energy = np.load(work / area / 'path_energy.npy', allow_pickle=True).item()['E_total'] / 3600
        if not np.isfinite(path).all() or not np.allclose(path[0], path[-1]):
            raise ValueError(f'航迹无效 {area} {method}')
        saved = dest.with_suffix('.partial.npz')
        np.savez_compressed(saved, path=path, seconds=seconds, primitives=primitives,
                            native_pct=coverage, energy_wh=energy)
        saved.replace(dest)
    return f'{area} {method} {seconds:.1f}s {energy:.2f}Wh {coverage:.2f}% {primitives} primitives'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers', type=int, default=8)
    parser.add_argument('--methods', nargs='+', choices=METHODS, default=METHODS)
    parser.add_argument('--resume', action='store_true', help='续跑同一版本中断的批次')
    args = parser.parse_args()
    check_source()
    areas = json.loads((OUTPUT / 'areas.json').read_text())['areas']
    CACHE.mkdir(exist_ok=True)
    with ProcessPoolExecutor(args.workers, initializer=init_worker) as pool:
        futures = []
        for method in args.methods:
            for item in areas:
                area = item['area']
                if args.resume and (CACHE / f'{area}_{method}.npz').exists():
                    continue
                futures.append(pool.submit(run_job, area, method))
        for job in as_completed(futures):
            print(job.result(), flush=True)


if __name__ == '__main__':
    main()
