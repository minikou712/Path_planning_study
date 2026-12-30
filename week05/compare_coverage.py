"""从项目根运行 python -B -m week05.compare_coverage，可选 --output 和 --save。"""

import argparse
from dataclasses import asdict
from itertools import accumulate
import json
from math import dist
from pathlib import Path

from week04.energy_model import battery_budget_wh
from week04.mountain_pv_scene import build_scene
from week05.coverage import CoverageConfig, CoverageGrid, compare_coverage


def build_report(scene, cfg, results):
    grid = CoverageGrid(scene, cfg)
    budget = battery_budget_wh(cfg.energy)
    safety = asdict(cfg.mission_config)
    del safety['energy']
    report = {
        'scene': asdict(scene.config),
        'config': asdict(cfg),
        'swath_spacing_m': cfg.swath_spacing_m,
        'coverage_domain': 'flyable XY cell centers, sweep exposures only',
        'target_area_m2': len(grid.target) * grid.cell_area_m2,
        'cell_area_m2': grid.cell_area_m2,
        'sortie_budget_wh': budget,
        'safety': safety,
        'results': {},
    }
    for result in results:
        area_ha = result.covered_cells * grid.cell_area_m2 / 10000
        report['results'][result.method] = {
            **result.to_dict(),
            'covered_area_ha': area_ha,
            'wh_per_covered_ha': result.energy_wh / area_ha if area_ha else None,
            'meets_coverage_target': result.coverage_ratio >= cfg.target_coverage,
            'within_sortie_budget': result.energy_wh <= budget,
        }
    return report


def plot_coverage(scene, cfg, results, destination):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.collections import LineCollection
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch, Rectangle

    grid = CoverageGrid(scene, cfg)
    ink, light = '#173247', '#597084'
    colors = ('#006f67', '#3658ad')
    with plt.rc_context({'font.sans-serif': ['Microsoft YaHei', 'Noto Sans SC', 'DejaVu Sans'],
                         'axes.unicode_minus': False, 'text.color': ink, 'axes.labelcolor': light,
                         'xtick.color': light, 'ytick.color': light, 'axes.edgecolor': '#cbdae0'}):
        fig = plt.figure(figsize=(13, 10.8), facecolor='white')
        fig.text(0.065, 0.95, '山地光伏场覆盖航线对照', fontsize=21, weight='bold')
        fig.text(0.065, 0.917, f'合成地形   /   种子 {scene.config.seed}      目标离地高度 {cfg.altitude_m:g} m'
                 f'      相机视场 {cfg.hfov_deg:g}° × {cfg.vfov_deg:g}°      覆盖目标 {cfg.target_coverage:.0%}',
                 fontsize=11, color=light)
        ymax = max(p[2] for result in results for p in result.waypoints) + 6
        xmax = max(result.total_length_m for result in results) / 1000
        for left, result, color, name in zip((0.065, 0.55), results, colors,
                                             ('CAPG 等高线', 'CPP 跨坡弓字形')):
            fig.text(left, 0.861, name, color=color, fontsize=16, weight='bold')
            fig.text(left, 0.824, f'{result.energy_wh:.2f} Wh     总爬升 {result.total_climb_m:.1f} m'
                     f'     覆盖率 {result.coverage_ratio:.2%}', fontsize=12)
            ax = fig.add_axes([left, 0.315, 0.405, 0.488])
            ax.contourf(scene.xs, scene.ys, scene.Z, levels=14, cmap='Greys', alpha=0.13)
            ax.contour(scene.xs, scene.ys, scene.Z, levels=14, colors='#bdc9ce', linewidths=0.5)
            for box in scene.obstacles + scene.nfzs:
                margin = cfg.mission_config.nfz_margin_m
                ax.add_patch(Rectangle((box.x_min - margin, box.y_min - margin),
                                       box.x_max - box.x_min + 2 * margin,
                                       box.y_max - box.y_min + 2 * margin, color='#9daab5', lw=0))
            missing = grid.target - grid.covered(result.sweeps)
            overlay = np.zeros((len(grid.ys), len(grid.xs), 4), dtype=np.uint8)
            overlay.reshape(-1, 4)[list(missing)] = (239, 153, 83, 255)
            ax.imshow(overlay, extent=(0, scene.config.width, 0, scene.config.height),
                      origin='lower', interpolation='nearest', zorder=1.5)
            for lines, stroke, style, width in ((result.transfers, '#4d6479', '--', 1),
                                                 (result.sweeps, color, '-', 1.65)):
                xy = [[p[:2] for p in line] for line in lines if len(line) > 1]
                ax.add_collection(LineCollection(xy, colors=stroke, linestyles=style, linewidths=width))
            ax.scatter(*scene.depot[:2], marker='*', s=190, color=ink, edgecolors='white', zorder=5)
            ax.set(aspect='equal', xlim=(0, scene.config.width), ylim=(0, scene.config.height),
                   xlabel='东向距离 (m)', ylabel='北向距离 (m)')
            profile = fig.add_axes([left, 0.103, 0.405, 0.134])
            points = result.waypoints
            km = list(accumulate((dist(a, b) / 1000 for a, b in zip(points, points[1:])), initial=0))
            # 转场可能只有两个端点，高程剖面仍需沿地形加密采样。
            chain = np.linspace(0, km[-1], 1500)
            east = np.interp(chain, km, [p[0] for p in points])
            north = np.interp(chain, km, [p[1] for p in points])
            ground = [scene.eval_terrain_z(x, y) for x, y in zip(east, north)]
            profile.fill_between(chain, ground, color='#e1e8e5')
            profile.plot(km, [p[2] for p in points], color=color, lw=1.6)
            profile.set(xlim=(0, xmax * 1.01), ylim=(min(0, scene.z_min), ymax),
                        ylabel='高程 (m)', xlabel='累计航程 (km)')
            profile.grid(axis='y', color='#d6e0e4', lw=0.6)
            profile.set_axisbelow(True)
        handles = [Line2D([], [], marker='*', ms=12, color=ink, ls='', label='起降点'),
                   Line2D([], [], color=ink, lw=1.8, label='扫描航带'),
                   Line2D([], [], color=light, ls='--', label='转场与往返'),
                   Patch(color='#9daab5', label='排除区及缓冲'),
                   Patch(color='#ef9953', label='漏扫网格'),
                   Patch(color='#e1e8e5', label='航线下方地形')]
        fig.legend(handles=handles, ncol=6, loc='lower center', frameon=False, bbox_to_anchor=(0.5, 0.005))
        destination.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(destination, dpi=160)
        plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    defaults = CoverageConfig()
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--altitude', type=float, default=defaults.altitude_m)
    parser.add_argument('--contour-spacing', type=float, default=defaults.contour_level_spacing_m)
    parser.add_argument('--side-overlap', type=float, default=defaults.side_overlap)
    parser.add_argument('--grid-step', type=float, default=defaults.coverage_grid_step_m)
    parser.add_argument('--output', type=Path, help='JSON 实验配置与结果')
    parser.add_argument('--save', type=Path, help='航线与高程对比图 PNG，需 Matplotlib')
    args = parser.parse_args(argv)
    try:
        scene = build_scene(seed=args.seed)
        cfg = CoverageConfig(altitude_m=args.altitude, side_overlap=args.side_overlap,
                             contour_level_spacing_m=args.contour_spacing, coverage_grid_step_m=args.grid_step)
        results = compare_coverage(scene, cfg)
    except ValueError as exc:
        parser.error(str(exc))
    report = build_report(scene, cfg, results)
    print('method               energy(Wh)    climb(m)   descent(m)   length(m)   coverage    safe')
    for item in results:
        print(f'{item.method:20} {item.energy_wh:10.2f} {item.total_climb_m:11.2f}'
              f' {item.total_descent_m:12.2f} {item.total_length_m:11.2f} {item.coverage_ratio:10.2%}    {item.safe}')
    print(f'CAPG routing = {results[0].routing}, grid cells = {results[0].target_cells}, seed = {args.seed}')
    if args.save:
        plot_coverage(scene, cfg, results, args.save)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + '\n',
                               encoding='utf-8')
    if any(item.coverage_ratio < cfg.target_coverage for item in results):
        print(f'Coverage target missed ({cfg.target_coverage:.1%}).')
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
