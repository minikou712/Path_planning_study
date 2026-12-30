"""从归档路径和同一批实验记录生成报告插图。"""

import json
from math import dist
from zipfile import ZipFile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import numpy as np
from scipy.ndimage import map_coordinates

from week06.figures import BLUE, GREEN, INK, RUST, SLATE, _frame, _heading, _save


LABELS = dict(direct='直接飞行', vertical='垂直越障', horizontal='水平绕障', astar='3D A*',
              theta='Theta*', rrt='RRT*', fixed='定高直返', retrace='原路返回',
              terrain='仿地直返', spatial='三维绕障')


def summary_plot(folder, avoidance, triggers):
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 5.5))
    fig.subplots_adjust(left=.10, right=.968, bottom=.21, top=.74, wspace=.30)
    _heading(fig, '绕开障碍后，闭环还要满足航点预算',
             '每组 20 条压力样本，障碍缓冲 3 m。返航从各分段在第 9 周直返净空最低的位置触发。')
    for ax, rows, key, title in [(axes[0], avoidance, 'method', '避障去程 + 原路返航'),
                                 (axes[1], triggers, 'strategy', '同一触发点的四种返航')]:
        names = list(dict.fromkeys(row[key] for row in rows))
        y, left = np.arange(len(names)), np.zeros(len(names))
        for statuses, label, color in [(('pass',), '通过且 ≤ 99 点', GREEN),
                                       (('over_limit',), '通过但超点数', '#7194be'),
                                       (('invalid', 'no_path'), '冲突或无解', '#efceba')]:
            values = np.array([sum(r[key] == k and r['status'] in statuses for r in rows) for k in names])
            ax.barh(y, values, left=left, color=color, height=.64, label=label)
            for j, value in enumerate(values):
                if value:
                    ax.text(left[j] + value / 2, j, str(value), ha='center', va='center', weight='bold',
                            color=INK if color == '#efceba' else 'white')
            left += values
        _frame(ax, title)
        ax.grid(False)
        ax.set_yticks(y, [LABELS[k] for k in names])
        ax.set_xticks([])
        ax.set_xlim(0, len(rows) // len(names))
        ax.invert_yaxis()
    fig.legend(*axes[0].get_legend_handles_labels(), loc='lower center', bbox_to_anchor=(.5, .045),
               ncols=3, frameon=False, fontsize=11)
    _save(fig, folder / 'comparison.png')


def profile_plot(folder, scene, selected):
    case = scene['case']
    with ZipFile(folder / 'paths.zip') as z:
        data = json.loads(z.read(case + '.json'))
    paths = data['returns'][selected['fixed']['step']]
    dem = np.asarray(data['surface'])
    width, height = scene['window']['width_m'], scene['window']['height_m']
    dx, dy = width / (dem.shape[1] - 1), height / (dem.shape[0] - 1)
    fig = plt.figure(figsize=(12.5, 7.3))
    gs = fig.add_gridspec(2, 2, left=.068, bottom=.135, top=.79, right=.955,
                          hspace=.62, wspace=.26, width_ratios=[1., 1.2])
    _heading(fig, '同一座山脊，两条返航路径',
             f'{case}  /  原航点 {scene["trigger_index"]}  ·  俯视图叠加模拟障碍，剖面沿各自路线取样。')
    plan = fig.add_subplot(gs[:, 0])
    samples = np.vstack([paths[k] for k in ('fixed', 'retrace', 'spatial')])
    x0, y0 = samples[:, :2].min(axis=0) - 55
    x1, y1 = samples[:, :2].max(axis=0) + 55
    x = np.linspace(max(x0, 0), min(x1, width), 200)
    y = np.linspace(max(y0, 0), min(y1, height), 240)
    yy, xx = np.meshgrid(y, x, indexing='ij')
    ground = map_coordinates(dem, [yy / dy, xx / dx], order=1, mode='nearest')
    cmap = LinearSegmentedColormap.from_list('hill', ['#f5f7f1', '#c3d8c9', '#739788'])
    plan.contourf(x, y, ground, levels=24, cmap=cmap)
    contours = plan.contour(x, y, ground, levels=8, linewidths=.6, colors='#638677', alpha=.7)
    plan.clabel(contours, fontsize=8, fmt='%d')
    for box in scene['boxes']:
        plan.add_patch(plt.Rectangle((box['x_min'], box['y_min']), box['x_max'] - box['x_min'],
                                     box['y_max'] - box['y_min'], color=INK, alpha=.4))
    for obj in scene['capsules']:
        a, b = obj['a'], obj['b']
        if obj['box']['name'] == 'cable':
            plan.plot([a[0], b[0]], [a[1], b[1]], color='#8a3761', lw=2.5)
        else:
            plan.add_patch(plt.Circle(a[:2], max(obj['radius'], 2.), color=INK, alpha=.7))
    for key, color, style in [('retrace', BLUE, ':'), ('fixed', RUST, '--'), ('spatial', GREEN, '-')]:
        route = np.asarray(paths[key])
        plan.plot(*route[:, :2].T, color=color, ls=style, lw=2.3, label=LABELS[key])
    for p, label in [(route[0], '触发点'), (route[-1], '起降点')]:
        plan.scatter(*p[:2], s=64, zorder=5, color=INK, edgecolor='white')
        plan.annotate(label, p[:2], xytext=(-8, -4), textcoords='offset points', ha='right', color=INK,
                      bbox=dict(facecolor='white', alpha=.8, edgecolor='none', pad=2))
    plan.set(xlim=(x[0], x[-1]), ylim=(y[-1] + 8, y[0]), aspect='equal', xlabel='向东 / m', ylabel='向南 / m')
    plan.spines[:].set_visible(False)
    plan.legend(ncols=3, loc='lower center', bbox_to_anchor=(.5, 1.01), frameon=False, columnspacing=1.2)
    for i, (key, color) in enumerate([('fixed', RUST), ('spatial', GREEN)]):
        ax = fig.add_subplot(gs[i, 1])
        path = paths[key]
        points = np.vstack([np.linspace(a, b, 151) for a, b in zip(path, path[1:])])
        distance = np.cumsum([0.] + [dist(a[:2], b[:2]) for a, b in zip(points, points[1:])])
        surface = map_coordinates(dem, [points[:, 1] / dy, points[:, 0] / dx], order=1, mode='nearest')
        low = min(surface.min(), points[:, 2].min()) - 10
        ax.fill_between(distance, low, surface, color='#c6dbd1', label='地表')
        ax.plot(distance, surface + 25, color=SLATE, lw=1.4, ls='--', label='地表 + 25 m')
        ax.plot(distance, points[:, 2], color=color, lw=2.6, label='航线')
        ax.set(xlim=(0, distance[-1]), ylim=(low, None), ylabel='高程 / m')
        value = selected[key]['minimum_m']
        _frame(ax, f'{LABELS[key]}   /   最低净空 {value:.2f} m')
    ax.set_xlabel('沿线累计水平距离 / m')
    ax.legend(ncols=3, loc='upper center', bbox_to_anchor=(.5, -.31), frameon=False)
    fig.text(.06, .035, '紫色线段为模拟电缆，深色图形为其他模拟物体。', color=SLATE, fontsize=9)
    _save(fig, folder / 'ridge.png')


def draw(folder, focus, rows, triggers, selected):
    with plt.rc_context({'font.sans-serif': ['Microsoft YaHei', 'SimHei', 'Noto Sans CJK SC', 'DejaVu Sans'],
                         'axes.unicode_minus': False, 'axes.labelcolor': SLATE, 'text.color': INK}):
        summary_plot(folder, rows, triggers)
        profile_plot(folder, focus, selected)
