"""从同一批原始实验记录绘制覆盖、消融和遗传算法收敛图。"""

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.ticker import MaxNLocator
import numpy as np


INK = '#152f45'
GREEN = '#007b70'
BLUE = '#3c60b2'
RUST = '#bf552d'
SLATE = '#566d80'
LABELS = {'zigzag': '跨坡弓字形', 'capg': '完整 CAPG', 'no_quantization': '去高度量化',
          'no_atsp': '贪心替代 ATSP', 'no_turn_price': '排序忽略转弯'}
ABLATIONS = list(LABELS)[2:]


def _heading(fig, title, note):
    fig.text(0.075, .933, title, fontsize=20, weight='bold', color=INK)
    fig.text(0.075, .882, note, fontsize=11, color=SLATE)


def _frame(ax, title):
    ax.set_title(title, fontsize=13, loc='left', pad=13, weight='bold', color=INK)
    ax.grid(axis='y', color='#dfe6eb', lw=.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, pad=6, colors=SLATE)
    ax.spines[:].set_visible(False)
    ax.yaxis.set_major_locator(MaxNLocator(nbins=5))


def _save(fig, path):
    fig.savefig(path, dpi=165, facecolor='white')
    plt.close(fig)


def coverage_plot(coverage, budget, target, path):
    ordered = coverage[coverage.method == 'capg'].sort_values('elevation_std_m')
    seeds = ordered.seed.to_list()
    x = np.arange(len(seeds))
    fig, axes = plt.subplots(2, 2, figsize=(14, 8.4))
    fig.subplots_adjust(left=.075, right=.965, top=.79, bottom=.105, wspace=.22, hspace=.55)
    _heading(fig, '山地覆盖  /  同一场景内的两条闭合航线',
             '各图横轴均为场景种子，按地形高程标准差从小到大排列。实线连接同场景结果，虚线标出单架次约束。')
    metrics = [('energy_wh', '全程能耗 · Wh', budget), ('total_climb_m', '总爬升 · m', None),
               ('coverage_pct', '扫描覆盖率 · %', target), ('total_turn_deg', '累计转角 · °', None)]
    for ax, (key, title, threshold) in zip(axes.flat, metrics):
        _frame(ax, title)
        values = coverage.pivot(index='seed', columns='method', values=key).reindex(seeds)
        # 错开成对的点，以便区分能耗差极小的两条航线。
        ax.plot([x - .12, x + .12], [values.zigzag, values.capg], color='#b6c8d2', lw=1.7)
        for method, offset, color, marker in [('zigzag', -.12, BLUE, 's'), ('capg', .12, GREEN, 'o')]:
            ax.scatter(x + offset, values[method], s=68, color=color, marker=marker, label=LABELS[method],
                       edgecolors='white', linewidths=.9, zorder=3)
        if threshold is not None:
            ax.axhline(threshold, ls='--', color=RUST, lw=1.35)
            ax.text(1.0, threshold, f'{threshold:g}', transform=ax.get_yaxis_transform(), color=RUST,
                    ha='right', va='bottom', size=10, backgroundcolor='white')
        ax.set_xticks(x, seeds)
        ax.margins(x=.10, y=.14)
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc='upper right', ncol=2,
               bbox_to_anchor=(.97, .98), frameon=False, fontsize=12)
    fig.text(.075, .025, '能耗包含往返、转场与转弯。覆盖率按有效地表网格的扫描曝光统计。', color=SLATE)
    _save(fig, path)


def ablation_plot(coverage, path):
    fig, axes = plt.subplots(2, 1, figsize=(14, 7.8))
    fig.subplots_adjust(left=.155, right=.97, top=.76, bottom=.11, hspace=.68)
    _heading(fig, 'CAPG 消融  /  移除一项后，每个场景变化多少',
             '每列对应一个固定种子，均与同种子的完整 CAPG 配对。蓝绿色表示降低，橙色表示升高，颜色深浅按各图独立缩放。')
    cmap = LinearSegmentedColormap.from_list('signed', [GREEN, '#f2f5f8', RUST])
    for ax, key, title in zip(axes, ['energy_wh', 'coverage_pct'],
                              ['能耗相对变化 · %     正值表示更耗电', '覆盖率变化 · 百分点     负值表示漏扫增加']):
        values = coverage.pivot(index='method', columns='seed', values=key)
        delta = values.loc[ABLATIONS].subtract(values.loc['capg'])
        if key == 'energy_wh':
            delta = 100 * delta.divide(values.loc['capg'])
        delta['均值'] = delta.mean(axis=1)
        bound = max(.01, np.nanmax(np.abs(delta.to_numpy())))
        ax.imshow(delta, cmap=cmap, vmin=-bound, vmax=bound, aspect='auto')
        ax.set_xticks(range(len(delta.columns)), delta.columns)
        ax.set_yticks(range(len(ABLATIONS)), [LABELS[k] for k in ABLATIONS])
        ax.set_title(title, loc='left', pad=14, fontsize=13, weight='bold', color=INK)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=9, colors=INK)
        ax.axvline(len(delta.columns) - 1.5, color='white', lw=4)
        for (i, j), value in np.ndenumerate(delta.to_numpy()):
            label = '—' if np.isnan(value) else ('0' if abs(value) < .005 else f'{value:+.2f}')
            ax.text(j, i, label, ha='center', va='center', fontsize=10.5,
                    color='white' if abs(value) > bound * .63 else INK)
    fig.text(.075, .02, '转弯消融仅改变转场排序。三组航线最终都计入转弯功耗。', color=SLATE)
    _save(fig, path)


def ga_plot(ga, path):
    fig, axes = plt.subplots(1, 2, figsize=(14, 6.4))
    fig.subplots_adjust(left=.08, right=.97, top=.74, bottom=.17, wspace=.24)
    _heading(fig, '故障点复查  /  能耗权重与 GA 收敛',
             '左图以各场景的距离组为参照。右图将每次运行的历史最优目标值除以本次首代值，再对场景取均值。')
    left, right = axes
    _frame(left, '相对距离组的完整回路能耗差 · Wh')
    values = ga.pivot(index='seed', columns='weight', values='energy_wh')
    delta = values.subtract(values[0.0], axis=0)
    left.axhline(0, color=SLATE, ls='--', lw=1)
    left.plot(delta.columns, delta.T, color='#a4b8c6', lw=1.1, marker='o', ms=3, alpha=.75)
    left.plot(delta.columns, delta.mean(), color=GREEN, marker='o', lw=3, label='配对均值')
    left.set_xticks(delta.columns)
    left.set_xlabel('能耗权重 α', labelpad=8)
    left.legend(frameon=False)
    _frame(right, '历史最优目标 / 首代最优目标 · %')
    colors = [BLUE, '#8f68b5', RUST, '#b38329', GREEN]
    for (weight, group), color in zip(ga.groupby('weight'), colors):
        curves = np.array(group.best_history.dropna().to_list())
        if not len(curves):
            continue
        relative = 100 * curves / curves[:, :1]
        right.plot(np.arange(1, curves.shape[1] + 1), relative.mean(axis=0),
                   label=f'α = {weight:g}', color=color, lw=2)
    generations = len(ga.best_history.dropna().iloc[0])
    right.set_xticks(np.linspace(1, generations, min(6, generations), dtype=int))
    right.set_xlabel('迭代代数', labelpad=8)
    right.legend(frameon=False, ncol=2)
    fig.text(.08, .03, 'α = 0 优化三维航程，α = 1 优化有向能耗。灰线对应各固定场景，负值表示比距离组省电。', color=SLATE)
    _save(fig, path)


def draw_all(coverage, ga, budget, target, folder):
    with plt.rc_context({'font.sans-serif': ['Microsoft YaHei', 'Noto Sans SC', 'DejaVu Sans'],
                         'font.size': 11, 'axes.unicode_minus': False, 'text.color': INK,
                         'axes.labelcolor': SLATE}):
        coverage_plot(coverage, budget, target, folder / 'coverage.png')
        ablation_plot(coverage, folder / 'ablation.png')
        ga_plot(ga, folder / 'convergence.png')
