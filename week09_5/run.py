"""在仓库根目录执行 python -B -m week09_5.run，重建离线压力实验及报告。"""

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile, ZIP_DEFLATED, ZipInfo

import rasterio

from week06_5.matched import FOV, GRID_STEP
from week06_5.terrain import RASTER, SHA256
from week09.run import _terrain
from week09_5.flight import Coverage, LEVELS, RESERVE, closed_stats, decide, inspect
from week09_5.planning import MAX_EXPANSIONS, METHODS, RRT_ITERATIONS, STEP, plan
from week09_5.returns import evaluate
from week09_5.scene import BUFFERS, LIMIT, MODEL, SEED, SPEED, cases, simulate


OUTPUT = Path(__file__).resolve().parent / 'outputs'


def write_csv(file, rows):
    fields = dict.fromkeys(k for row in rows for k in row)
    with file.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def experiment(case, terrain):
    world = simulate(case, terrain)
    coverage = Coverage(world, case.path)
    trigger = int(case.record['direct_index'])
    scene = dict(case=case.name, file=case.record['file'], sha256=case.record['sha256'],
                 seed=case.seed, window=case.window, origin_m=world.origin, trigger_index=trigger,
                 previous_min_m=float(case.record['direct_min_m']), simulated=True,
                 boxes=[asdict(o) for o in world.boxes], capsules=[asdict(o) for o in world.barriers])
    avoidance, tracks = [], {}
    reference = None
    for margin in BUFFERS:
        world.margin = margin
        for method in METHODS:
            route, omitted, reason = plan(world, case, method)
            row = dict(case=case.name, buffer_m=margin, method=method, status=reason,
                       original_photos=int(case.record['photos']), omitted='|'.join(map(str, omitted)))
            avoidance.append(row)
            if not route:
                continue
            path, stats = closed_stats(route, world.origin)
            row.update(stats, **inspect(world, path, takeoff=True))
            row['missed'] = row['original_photos'] - row['photos']
            row['coverage_pct'] = coverage.retained(route)
            row['status'] = 'invalid'
            if row['valid']:
                row['status'] = 'pass' if len(path) <= LIMIT else 'over_limit'
            if method != 'direct' and not row['valid']:
                raise ValueError(f'{case.name} {method} 复核失败')
            tracks[f'{margin}_{method}'] = [asdict(p) for p in route]
            if margin == 3 and method == 'theta':
                reference = route
    if not reference:
        raise ValueError(f'{case.name} 缺少统一返航对照的去程')
    world.margin = 3
    returns, checks, options = evaluate(world, reference)
    for row in returns:
        row.update(case=case.name, previous_trigger=row['index'] == trigger)
    for i, check in enumerate(checks):
        check['case'] = case.name
        # 当前电量须同时覆盖下一段、到点动作、从下一点返航和落地余量。
        check['continue_pct'] = None
        if i + 1 < len(checks):
            need = checks[i + 1]['required_start_pct']
            if need is not None:
                check['continue_pct'] = need - 100 * check['spent_wh'] / MODEL.battery_wh
    battery = []
    for initial in LEVELS:
        status, i = decide(checks, initial)
        row = dict(case=case.name, initial_pct=initial, decision=status, step=i)
        if i is not None:
            check = checks[i]
            remaining = initial - 100 * check['spent_wh'] / MODEL.battery_wh
            energy = check['spent_wh'] + check['return_wh']
            row.update(index=check['index'], strategy=check['strategy'], remaining_pct=remaining,
                       trigger_pct=check['trigger_pct'], continue_pct=check['continue_pct'],
                       landed_pct=initial - 100 * energy / MODEL.battery_wh, total_wh=energy,
                       photos=check['photos'], missed=int(case.record['photos']) - check['photos'],
                       coverage_pct=coverage.retained(reference[:i + 1]))
            if row['landed_pct'] < RESERVE - 1e-8:
                raise ValueError('返航触发晚于预留阈值')
        battery.append(row)
    routes = dict(outbound=tracks, returns=options, surface=terrain.z.tolist())
    return scene, avoidance, returns, checks, battery, routes


def batch(folder):
    scenes = []
    tables = {k: [] for k in ('avoidance', 'returns', 'thresholds', 'battery')}
    with ZipFile(folder / 'paths.zip', 'w') as archive, rasterio.open(RASTER) as src:
        for case in cases():
            scene, avoid, returns, checks, battery, routes = experiment(case, _terrain(src, case.window))
            scenes.append(scene)
            for rows, part in zip(tables.values(), [avoid, returns, checks, battery]):
                rows.extend(part)
            archive.writestr(ZipInfo(case.name + '.json'), json.dumps(routes, allow_nan=False),
                             compress_type=ZIP_DEFLATED)
            print(case.name, len(avoid), len(checks), flush=True)
    if not scenes:
        raise ValueError('缺少可用航迹')
    for name, rows in tables.items():
        write_csv(folder / (name + '.csv'), rows)
    params = dict(raster=RASTER.name, sha256=SHA256, axes='east_m,south_m,DSM_m',
                  simulated_obstacles=True, field_obstacles='unchecked', airspace='unchecked',
                  model=asdict(MODEL), speed_mps=SPEED, max_points=LIMIT, buffers_m=BUFFERS,
                  first_seed=SEED, step_m=STEP, grid_expansions=MAX_EXPANSIONS,
                  rrt_iterations=RRT_ITERATIONS, initial_pct=LEVELS, reserve_pct=RESERVE,
                  fov_deg=FOV, footprint_grid_m=GRID_STEP, scenes=scenes)
    (folder / 'scenes.json').write_text(json.dumps(params, indent=2, allow_nan=False), encoding='utf-8')
    return scenes, tables


def main():
    from week09_5.report import render
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    dest = parser.parse_args().output
    dest.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=dest) as tmp:
        folder = Path(tmp)
        scenes, tables = batch(folder)
        render(folder, scenes, tables)
        for file in folder.iterdir():
            file.replace(dest / file.name)
    print(dest / 'report.html')


if __name__ == '__main__':
    main()
