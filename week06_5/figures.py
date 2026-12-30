"""黄山配对数据及三维航迹的平面投影。"""

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import numpy as np

from week06.figures import BLUE, GREEN, INK, RUST, SLATE, _frame, _heading, _save
from week06_5.terrain import OUTPUT, TRACKS


BANDS = {'minimal': '极缓', 'low': '低起伏', 'medium': '中起伏', 'high': '高起伏'}
NAMES = {'grid': '均匀网格', 'adaptive': '自适应弓字形', 'capg': 'CAPG', 'grid60': '网格 60°',
         'greedy': '贪心替代 ATSP', 'unquantized': '去量化', 'q1': '容差 1 m',
         'q10': '容差 10 m', 'smooth': '基元平滑', 'bilinear': '去量化 · 双线性'}
COLORS = {'capg': GREEN, 'adaptive': BLUE, 'grid': RUST}


def change(data, method, base, metric='energy_wh'):
    """逐地块相对变化。只接受已筛选的单个实验与目标，缺失或重复会报错。"""
    pair = data.pivot(index='area', columns='method', values=metric)[[method, base]]
    if len(pair) != 20 or pair.isna().any().any() or (pair[base] <= 0).any():
        raise ValueError(f'配对不完整 {method}/{base}')
    return 100 * (pair[method] / pair[base] - 1)


def by_band(data, baseline, metric='energy_wh'):
    saving = -change(data, 'capg', baseline, metric)
    band = data[data.method == 'capg'].set_index('area').band
    return saving.groupby(band).mean().reindex(list(BANDS))


def routes(data):
    fig, axes = plt.subplots(2, 3, figsize=(14, 10.5))
    fig.subplots_adjust(left=.065, bottom=.082, right=.98, top=.82, wspace=.08, hspace=.22)
    fig.text(.075, .948, '黄山地形上的模拟航迹  /  同一地块的三种覆盖方法', fontsize=20, weight='bold', color=INK)
    fig.text(.075, .905, '目标覆盖率 98%。底图为 AW3D30 插值地表，每行从浅至深表示局部高程从低到高。',
             color=SLATE, fontsize=11)
    terrain = LinearSegmentedColormap.from_list('relief', ['#f7f2df', '#ccddd2', '#9fbab7', '#839da8'])
    with np.load(TRACKS) as saved:
        for row, name in enumerate(('minimal_03', 'high_01')):
            surface = saved[name]
            for col, method in enumerate(('grid', 'adaptive', 'capg')):
                ax = axes[row, col]
                rec = data[(data.area == name) & (data.method == method)].iloc[0]
                path = saved[rec.key]
                ax.imshow(surface, extent=(0, 1, 1, 0), cmap=terrain, interpolation='bilinear')
                ax.contour(np.linspace(0, 1, surface.shape[1]), np.linspace(0, 1, surface.shape[0]),
                           surface, levels=12, colors='white', alpha=.6, linewidths=.55)
                # 坐标是向东、向南的局部米制坐标，图上方朝北。
                x, y = path[:, 0] / rec.width_m, path[:, 1] / rec.height_m
                ax.plot(x, y, color=COLORS[method], lw=1.05, alpha=.95)
                ax.scatter([0], [0], color=INK, s=36, edgecolor='white', zorder=5, clip_on=False)
                ax.set(xlim=(0, 1), ylim=(1, 0), xticks=[], yticks=[])
                ax.spines[:].set_visible(False)
                ax.set_title(f'{NAMES[method]}    {rec.energy_wh:,.0f} Wh', loc='left', color=INK,
                             fontsize=12, pad=10, weight='bold')
                if col == 0:
                    ax.set_ylabel(f'{BANDS[rec.band]}  /  σ = {rec.sigma_m:.1f} m', labelpad=11, fontsize=12)
    fig.text(.075, .03, '上排 minimal_03，下排 high_01。每幅约 955 × 959 m，左上角为起止点，线条含扫描、转场与返航。', color=SLATE)
    _save(fig, OUTPUT / 'routes.png')


def savings(matched, at98):
    fig, (left, right) = plt.subplots(1, 2, figsize=(14, 6.6))
    fig.subplots_adjust(left=.075, bottom=.18, top=.74, right=.97, wspace=.24)
    _heading(fig, '相同相机与覆盖目标下，CAPG 节省了多少电量？',
             '每个地块用自身基线计算节能率，再对地块等权平均。各档 5 个地块，三个目标均重新规划。')
    _frame(left, '98% 目标下相对两种基线的节能率 · %')
    x = np.arange(len(BANDS))
    for method, offset in [('grid', -.19), ('adaptive', .19)]:
        values = by_band(at98, method)
        bars = left.bar(x + offset, values, width=.34, color=COLORS[method], label=NAMES[method])
        left.bar_label(bars, fmt='%.1f', padding=5, fontsize=10)
    left.set_xticks(x, list(BANDS.values()))
    left.set_ylim(0, 50)
    left.legend(ncol=2, loc='upper left', frameon=False)
    _frame(right, '各覆盖目标下的平均总能耗 · Wh')
    for method, color in COLORS.items():
        values = matched[matched.method == method].groupby('target_pct').energy_wh.mean()
        right.plot(values.index, values, 'o-', color=color, lw=2.4, ms=8, label=NAMES[method])
        for target, value in values.items():
            dy = -20 if method == 'adaptive' else 10
            right.annotate(f'{value:.0f}', (target, value), xytext=(0, dy), ha='center',
                           textcoords='offset points', color=color)
    right.set_xticks([97, 98, 99], ['97%', '98%', '99%'])
    right.set(xlim=(96.8, 99.2), ylim=(1150, 2110))
    right.legend(ncol=3, loc='upper left', frameon=False, fontsize=10)
    fig.text(.075, .042, '统一视场 60° × 45°，离地目标 50 m。只有指定曝光点计入覆盖，能耗计入全程，采用作者公开模型。', color=SLATE)
    _save(fig, OUTPUT / 'savings.png')


def sensitivity(reference, at98):
    fig, (left, right) = plt.subplots(1, 2, figsize=(14, 6.8))
    fig.subplots_adjust(left=.13, right=.975, bottom=.18, top=.75, wspace=.32)
    _heading(fig, '消融实验  /  转场排序、高度量化和转弯功耗',
             '左图每个圆点为一个地块，菱形为均值。右图固定同一批航迹，只改变计分模型，负值表示 CAPG 更耗电。')
    _frame(left, '相对各组完整 CAPG 的能耗变化 · %')
    methods = ['greedy', 'unquantized', 'q1', 'q10', 'smooth', 'bilinear']
    for i, method in enumerate(methods):
        series = change(reference if i < 2 else at98, method, 'capg').sort_values()
        color = BLUE if i < 2 else GREEN
        left.scatter(series, i + np.linspace(-.15, .15, len(series)), color=color, alpha=.42, s=25)
        left.scatter(series.mean(), i, color=color, s=80, marker='D', edgecolors='white')
        left.text(81, i, f'{series.mean():+.2f}', va='center', ha='right', color=INK, fontsize=10.5)
    left.set_yticks(range(len(methods)), [NAMES[m] for m in methods])
    left.set(ylim=(len(methods)-.45, -.55), xlim=(-9, 82))
    left.axvline(0, lw=1, ls='--', color=SLATE)
    _frame(right, '98% 目标下相对弓字形的节能率 · %')
    x = np.arange(len(BANDS))
    for metric, label, color in [('energy_wh', '作者模型', GREEN), ('week06_no_turn_wh', '第 6 周 · 去转弯项', BLUE),
                                  ('week06_wh', '第 6 周 · 含转弯项', RUST)]:
        right.plot(x, by_band(at98, 'adaptive', metric), 'o-', label=label, color=color, ms=7, lw=2.1)
    right.set_xticks(x, list(BANDS.values()))
    right.axhline(0, color=SLATE, lw=1, ls='--')
    right.set_ylim(-7, 52)
    right.legend(loc='upper left', frameon=False, fontsize=10)
    fig.text(.075, .04, '左图蓝色为作者脚本消融，绿色为统一 98% 目标的扩展实验。高度容差控制扫描高度调整，候选等高距固定为 5 m。', color=SLATE)
    _save(fig, OUTPUT / 'ablation.png')


def draw(reference, matched, at98):
    with plt.rc_context({'font.sans-serif': ['Microsoft YaHei', 'Noto Sans SC', 'DejaVu Sans'],
                         'font.size': 11, 'axes.unicode_minus': False, 'text.color': INK,
                         'axes.labelcolor': SLATE}):
        routes(at98)
        savings(matched, at98)
        sensitivity(reference, at98)
