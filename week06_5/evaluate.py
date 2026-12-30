"""归档全部航迹，并从归档独立复算几何、相机覆盖和两种能耗模型。"""

import argparse
import csv
import io
import json
from platform import python_version
import sys

import numpy as np
import ortools
import scipy

from week04.energy_model import path_energy
from week06_5 import matched, reference
from week06_5.terrain import AREAS, METRICS, OUTPUT, REVISION, SOURCE, TRACKS, check_source


def jobs():
    for method in reference.METHODS:
        yield 'reference', 0, method
    for target in matched.TARGETS:
        for method in matched.PRIMARY:
            yield 'matched', target, method
    for method in matched.VARIANTS:
        yield 'matched', 98, method


def collect(areas):
    """归档用数值数组和 JSON，回放无需 pickle 或依赖临时文件夹。"""
    arrays = {}
    records = []
    for item in areas:
        area = item['area']
        arrays[area] = np.load(AREAS / f'{area}_dem.npy')
        for suite, target, method in jobs():
            if suite == 'reference':
                file = reference.CACHE / f'{area}_{method}.npz'
            else:
                file = matched.CACHE / f'{area}_{target}_{method}.npz'
            key = f'{suite}_{file.stem}'
            with np.load(file) as data:
                arrays[key] = data['path']
                if suite == 'matched':
                    arrays[key + '_shots'] = data['shots']
                info = {k: data[k].item() for k in data.files if k not in ('path', 'shots')}
                records.append(dict(key=key, suite=suite, area=area, target=target, method=method, **info))
    arrays['records'] = json.dumps(records, allow_nan=False)
    arrays['revision'] = REVISION
    tmp = TRACKS.with_suffix('.partial.npz')
    np.savez_compressed(tmp, **arrays)
    tmp.replace(TRACKS)
    config = dict(revision=REVISION, python=python_version(), numpy=np.__version__, ortools=ortools.__version__,
                  scipy=scipy.__version__, seed=42, agl_m=matched.AGL, reference_grid_hfov_deg=90,
                  reference_capg_target_pct=98, reference_time_limit_s=60, reference_solver='GUIDED_LOCAL_SEARCH',
                  targets_pct=matched.TARGETS, matched_fov_deg=matched.FOV, matched_solver='GREEDY_DESCENT',
                  matched_grid_step_m=matched.GRID_STEP, matched_transfer_step_m=matched.TRANSFER_STEP,
                  tolerance_m=matched.TOLERANCE, contour_interval_m=5, reference_methods=reference.METHODS)
    (OUTPUT / 'settings.json').write_text(json.dumps(config, indent=2) + '\n', encoding='utf-8')


def score(item, surface, record, path, shots, model):
    if not np.isfinite(path).all() or not np.allclose(path[0], path[-1], rtol=0, atol=1e-6):
        raise ValueError('存在异常航点或回路未闭合')
    if (path[:, :2] < -1e-6).any() or (path[:, :2] > surface.size + 1e-6).any():
        raise ValueError('航迹超出高程窗口')
    energy = model.calculate_path_energy(path)
    wh = energy['E_total'] / 3600
    week6 = path_energy(path.tolist(), continuous=True)
    fixed_wh = fixed_pct = fixed_climb = ''
    if shots is not None:
        if not (0 < shots[0] and shots[-1] < len(path) - 1 and np.all(np.diff(shots) > 0)):
            raise ValueError('曝光索引异常')
        pct = surface.mask(path[shots]).mean() * 100
        if pct != record['coverage_pct'] or pct < record['target']:
            raise ValueError('统一曝光覆盖核验失败')
        if record['method'] == 'unquantized':
            # 固定扫描次序、转场、曝光集合与平面轨迹，只替换曝光点取高，排除重排的影响。
            fixed = path.copy()
            fixed[shots] = surface.drape(path[shots, :2])
            fixed_wh = model.calculate_path_energy(fixed)['E_total'] / 3600
            fixed_pct = surface.mask(fixed[shots]).mean() * 100
            fixed_climb = np.diff(fixed[:, 2]).clip(min=0).sum()
    else:
        if not np.isclose(wh, record['energy_wh'], rtol=1e-10):
            raise ValueError('原生能耗复核失败')
        pct = record['native_pct']
    # 原生统计中有些方法只开航点相机，另存全程航点统一视场的诊断值，不能当作扫描覆盖率。
    all_points_pct = 100 * surface.mask(path).mean()
    agl = path[:, 2] - surface.elevation(path[:, :2])
    delta = np.diff(path, axis=0)
    return dict(key=record['key'], suite=record['suite'], area=item['area'], band=item['band'],
                sigma_m=item['sigma_m'], missing_cells=item['missing_count'], method=record['method'],
                target_pct=record['target'] or '', coverage_pct=pct, all_points_pct=all_points_pct,
                energy_wh=wh, xy_wh=energy['E_d_xy']/3600, z_wh=energy['E_d_z']/3600,
                xy_accel_wh=energy['E_a_xy']/3600, z_accel_wh=energy['E_a_z']/3600,
                wh_per_ha=wh/(surface.size.prod()*pct/1e6), distance_m=week6.distance_m,
                horizontal_m=np.linalg.norm(delta[:, :2], axis=1).sum(), climb_m=delta[:, 2].clip(min=0).sum(),
                turn_deg=week6.total_turn_deg, turn_wh=week6.turn_wh, week06_wh=week6.total_wh,
                fixed_linear_wh=fixed_wh, fixed_linear_pct=fixed_pct, fixed_linear_climb_m=fixed_climb,
                week06_no_turn_wh=week6.total_wh-week6.turn_wh, agl_std_m=agl.std(), min_waypoint_agl_m=agl.min(),
                primitives=record['primitives'], extra_shots=record.get('extra', 0),
                shots=len(shots) if shots is not None else '', waypoints=len(path), elapsed_s=record['seconds'])


def rescore(areas):
    sys.path.insert(0, str(SOURCE))
    from uav_energy_model import UAVEnergyModel

    model = UAVEnergyModel()
    rows = []
    with np.load(TRACKS) as archive:
        records = json.loads(str(archive['records']))
        expected = [(a['area'], *job) for a in areas for job in jobs()]
        actual = [(r['area'], r['suite'], r['target'], r['method']) for r in records]
        if expected != actual or str(archive['revision']) != REVISION:
            raise ValueError('航迹清单与实验设置不一致')
        for item in areas:
            name = item['area']
            surface = matched.Surface(archive[name], item['width_m'], item['height_m'])
            for r in records:
                if r['area'] != name:
                    continue
                key = r['key']
                shots = archive[key + '_shots'] if r['suite'] == 'matched' else None
                rows.append(score(item, surface, r, archive[key], shots, model))
    stream = io.StringIO()
    writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return stream.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--collect', action='store_true', help='从刚完成的两批实验生成轨迹归档')
    parser.add_argument('--verify', action='store_true', help='复算归档后与 metrics.csv 逐字段比对')
    args = parser.parse_args()
    check_source()
    areas = json.loads((OUTPUT / 'areas.json').read_text())['areas']
    if args.collect:
        collect(areas)
    csv_text = rescore(areas)
    if args.verify:
        if METRICS.read_text(encoding='utf-8-sig') != csv_text:
            raise ValueError('复算与已保存 CSV 不同')
        print('Verified', METRICS)
    else:
        METRICS.write_text(csv_text, encoding='utf-8-sig')
        print('Saved', METRICS)


if __name__ == '__main__':
    main()
