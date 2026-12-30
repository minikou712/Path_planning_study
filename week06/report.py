"""依据保存的实验 JSON 重新计算配对统计、CSV、图和 Markdown 报告。"""

import argparse
import json
from pathlib import Path

import pandas as pd

from week04.energy_model import EnergyModelConfig, battery_budget_wh
from week06.benchmark import OUTPUT, level_energy_per_meter
from week06.figures import ABLATIONS, LABELS, draw_all


def frames(data):
    config = data['config']
    if [t['seed'] for t in data['trials']] != config['seeds']:
        raise ValueError('场景记录和种子配置不一致')
    coverage, inspection = [], []
    for trial in data['trials']:
        meta = dict(seed=trial['seed'], elevation_std_m=trial['elevation_std_m'])
        if ([r['method'] for r in trial['coverage']] != list(config['variants']) or
                [r['weight'] for r in trial['inspection']] != config['weights']):
            raise ValueError(f"种子 {trial['seed']} 缺少配对记录或组别重复")
        coverage.extend({**meta, **row} for row in trial['coverage'])
        inspection.extend({**meta, **row} for row in trial['inspection'])
    cov = pd.json_normalize(coverage, sep='_')
    cov['coverage_pct'] = 100 * cov.coverage_ratio
    return cov, pd.DataFrame(inspection)


def paired(frame, group, method, baseline):
    """逐个种子匹配，百分比先按各自基线计算，再在配对场景中取均值。"""
    left = frame[frame[group] == method].set_index('seed')
    right = frame[frame[group] == baseline].set_index('seed')
    delta = left.energy_wh - right.energy_wh
    return pd.DataFrame({'wh': delta, 'pct': 100 * delta / right.energy_wh,
                         'both': left.success & right.success}).dropna()


def table(columns, rows):
    def line(row):
        return '| ' + ' | '.join(map(str, row)) + ' |'
    return '\n'.join([line(columns), line(['---'] + ['---:'] * (len(columns) - 1)),
                      *(line(row) for row in rows)])


def mean_sd(series):
    return f'{series.mean():.2f} ± {series.std():.2f}'


def summary_table(frame, group):
    coverage = group == 'method'
    columns = ['方法' if coverage else '权重 α', '达标', '能耗 (Wh)', '航程 (m)', '爬升 (m)', '总转角 (°)']
    columns += ['覆盖率', 'Wh/ha'] if coverage else ['GA 求解 (s)']
    columns.append('规划 (s)')
    rows = []
    for key, records in frame.groupby(group, sort=False):
        distance = records.total_length_m if coverage else records.distance_m
        climb = records.total_climb_m if coverage else records.climb_m
        row = [LABELS[key] if coverage else f'{key:g}', f'{records.success.sum()}/{len(records)}',
               mean_sd(records.energy_wh), f'{distance.mean():.1f}', f'{climb.mean():.1f}',
               f'{records.total_turn_deg.mean():.0f}']
        if coverage:
            row.extend([f'{records.coverage_pct.mean():.2f}%', f'{records.wh_per_ha.mean():.2f}'])
        else:
            row.append(f'{records.solve_s.mean():.3f}')
        rows.append([*row, mean_sd(records.elapsed_s)])
    return table(columns, rows)


def change_table(cov):
    rows = []
    for name in ABLATIONS:
        diff = paired(cov, 'method', name, 'capg')
        change = cov[cov.method == name].set_index('seed').coverage_pct
        change = change - cov[cov.method == 'capg'].set_index('seed').coverage_pct
        rows.append([LABELS[name], f'{diff.wh.mean():+.2f}', f'{diff.pct.mean():+.2f}%',
                     f'{diff.pct.std():.2f}%', f'{change.mean():+.2f}',
                     f'{(diff.wh > 1e-8).sum()} / {(diff.wh.abs() <= 1e-8).sum()} / {(diff.wh < -1e-8).sum()}'])
    return table(['改动', 'ΔWh', '平均相对变化', '相对变化标准差', 'Δ覆盖率 (百分点)', '多耗 / 持平 / 少耗'], rows)


def failure_notes(cov, ga):
    lines = []
    for name, rows in cov.groupby('method', sort=False):
        for field, label in [('within_budget', '超过单架次预算'), ('meets_target', '覆盖率低于目标')]:
            seeds = rows.loc[rows[field].eq(False), 'seed'].tolist()
            if seeds:
                lines.append(f"- {LABELS[name]}（种子 {'、'.join(map(str, seeds))}）{label}。")
    for row in ga[ga.energy_wh.notna() & ~ga.success].itertuples():
        lines.append(f'- 巡检 α = {row.weight:g}（种子 {row.seed}）超过单架次预算。')
    for frame, key in ((cov, 'method'), (ga, 'weight')):
        if 'error' in frame:
            for _, row in frame[frame.error.notna()].iterrows():
                lines.append(f"- 种子 {row.seed}，{key} = {row[key]}，{row.error}。")
    return '\n'.join(lines) or '全部场景达标。'


def breakdown(cov):
    columns = ['hover', 'horizontal_drag', 'vertical', 'acceleration', 'power_floor_clamp', 'turn']
    components = [f'energy_components_wh_{name}' for name in columns]
    means = cov.groupby('method')[components].mean()
    rows = [[LABELS[name], *(f'{v:.2f}' for v in means.loc[name])] for name in ['zigzag', 'capg']]
    rows.append(['CAPG − 弓字形', *(f'{v:+.2f}' for v in means.loc['capg'] - means.loc['zigzag'])])
    return table(['平均能耗 (Wh)', '悬停基准', '水平阻力', '垂直', '加速', '功率截断', '转弯'], rows)


def scene_table(cov, ga):
    energy = cov.pivot(index='seed', columns='method', values='energy_wh')
    points = ga.pivot(index='seed', columns='weight', values='energy_wh')
    rows = []
    for row in cov[cov.method == 'capg'].itertuples():
        seed = row.seed
        values = [*energy.loc[seed, list(LABELS)], points.loc[seed, 0], points.loc[seed, 1]]
        rows.append([seed, f'{row.elevation_std_m:.2f}', *(f'{v:.2f}' for v in values)])
    return table(['种子', '地形 σ (m)', '弓字形', 'CAPG', '去量化', '贪心', '去转弯定价', 'GA 距离', 'GA 能耗'], rows)


def build_report(data, cov, ga, energy, target):
    config, env = data['config'], data['environment']
    scene, cfg, genetic = config['scene'], config['coverage'], config['ga']
    budget = battery_budget_wh(energy)
    n = len(config['seeds'])
    full = cov[cov.method == 'capg'].set_index('seed')
    base = cov[cov.method == 'zigzag'].set_index('seed')
    diff = paired(cov, 'method', 'capg', 'zigzag')
    both = diff[diff.both]
    losses = '、'.join(f'{seed}（多耗 {wh:.2f} Wh）' for seed, wh in diff.wh.items() if wh > 0) or '无'
    saving_area = 100 * (1 - full.wh_per_ha / base.wh_per_ha)
    greedy = cov[cov.method == 'no_atsp']
    draped = cov[cov.method == 'no_quantization']
    best = ga.groupby('weight').energy_wh.mean().idxmin()
    best_diff = paired(ga, 'weight', best, 0)
    histories = ga.best_history.dropna()
    improved = sum(h[-1] < h[0] - 1e-8 for h in histories)
    rate = level_energy_per_meter(energy)
    seed_list = '、'.join(map(str, config['seeds']))
    return f'''# 第 6 周 · 山地光伏航线对照实验

**等高线 CAPG 在 {len(diff)} 组配对中有 {(diff.wh < 0).sum()} 组更省电，平均节能 {-diff.pct.mean():.2f}%。** 在覆盖率至少 {target:g}%、单架次最多 {budget:.1f} Wh 的条件下，完整 CAPG 达标 {full.success.sum()}/{n}，跨坡弓字形达标 {base.success.sum()}/{n}。两者同时达标的 {len(both)} 组中，CAPG 有 {(both.wh < 0).sum()} 组更省电，平均节能 {-both.pct.mean():.2f}%。

本次共运行 {len(cov)} 条区域覆盖任务和 {len(ga)} 条故障点巡检任务。地形和故障点由固定种子合成，能耗来自模型估算。计时来自本机运行。实验尚缺现场电量和影像质量数据。

[逐次覆盖数据 CSV](coverage.csv) · [逐次巡检数据 CSV](inspection.csv) · [配置、航点顺序与逐代记录 JSON](results.json)

## 覆盖航线的收益与代价

{summary_table(cov, 'method')}

均值覆盖全部生成的航线，包含超预算和漏扫样本。± 后为跨种子的样本标准差。节能率逐场景计算 `(弓字形 Wh − CAPG Wh) / 弓字形 Wh` 后等权平均。每公顷能耗以实际扫到的有效面积为分母。

[![弓字形和 CAPG 在各场景的总能耗、爬升、覆盖率和转角](coverage.png)](coverage.png)

CAPG 全程平均少耗 {-diff.wh.mean():.2f} Wh，少爬升 {(base.total_climb_m - full.total_climb_m).mean():.1f} m。它在覆盖达到目标后停止生长，平均覆盖率比弓字形低 {(base.coverage_pct - full.coverage_pct).mean():.2f} 个百分点。按实际覆盖公顷数折算后，配对节能率为 {saving_area.mean():.2f}%，双方均达标时为 {saving_area[both.index].mean():.2f}%。

### 能量用在了哪里

{breakdown(cov)}

模型取水平与垂直运动所需时间的较大值作为航段时长。减少连续爬坡会缩短限速航段的时间，进而降低按时长累计的悬停基准能耗。CAPG 的扫描爬升均值为 {full.sweep_climb_m.mean():.1f} m，爬升集中在起降和转场。曲折的等高线又增加了转弯能耗。CAPG 更耗电的种子为 {losses}，可在下方逐场景表中对照地形起伏。仅凭这些样本难以确定选择扫描方向的通用地形阈值。

## 逐项消融

每次只改动一项，保持场景与水平扫描基元一致。能耗变化为 `(消融组 Wh − 完整 CAPG Wh) / 完整 CAPG Wh` 的配对均值。覆盖率直接相减，单位为百分点。

{change_table(cov)}

[![三个消融组相对完整 CAPG 的能耗及覆盖率变化](ablation.png)](ablation.png)

- **排序**。用有向能耗最近邻逐次选择基元及飞行方向，省去 OR-Tools 的 ATSP 局部搜索。平均转场从 {full.transition_length_m.mean():.0f} m 变为 {greedy.transition_length_m.mean():.0f} m，规划从 {full.elapsed_s.mean():.2f} s 变为 {greedy.elapsed_s.mean():.2f} s。预算内完成的有 {greedy.within_budget.sum()}/{n} 组。
- **高度量化**。将每条等高线上的定高航点改为逐点仿地，重新排序并复核净空及足迹。扫描爬升变为 {draped.sweep_climb_m.mean():.2f} m，转场均长变为 {draped.transition_length_m.mean():.0f} m。固定基元后不补扫，{(draped.meets_target == False).sum()} 组低于覆盖目标，最低覆盖率 {draped.coverage_pct.min():.2f}%。
- **转弯定价**。仅在转场排序时忽略转场内部的转弯功耗，所有方案最终都按整条航迹重算，包含扫描和转场交接处的航向变化。完整 CAPG 平均为转弯消耗 {full.energy_components_wh_turn.mean():.2f} Wh。上表衡量的是改变排序代价带来的影响。

## {scene['n_faults']} 点巡检与能耗权重

{summary_table(ga, 'weight')}

同一场景共用安全有向航段和起降点，各权重使用同一随机种子。α = 0 直接优化三维距离 D（m），α = 1 优化有向航段能耗 E（Wh）。中间组以 `(1 − α) × r × D + α × E` 为目标，水平匀速系数 r = {rate:.6f} Wh/m。GA 使用 {genetic['pop_size']} 个体、{genetic['generations']} 代、OX 交叉、混合变异和精英 2-opt。

**本批平均能耗最低的权重为 α = {best:g}**，相比距离组在 {(best_diff.wh < 0).sum()}/{len(best_diff)} 组中更省电，配对平均节能 {-best_diff.pct.mean():.2f}%。排序代价按航段相加，整条回路的评估另计起降和拍照点进出航向的变化。每个场景各权重只运行一次，最佳权重仍需在独立场景上验证。

[![五档权重的能耗差及归一化收敛曲线](convergence.png)](convergence.png)

首代已执行 2-opt。{len(histories)} 条收敛记录中，{improved} 条在后续迭代继续改进。右图按各次运行的首代值归一化，反映各自排序目标的变化。完整回路的实际计分见左图及表格。

## 逐场景核对

各能耗列单位为 Wh。σ 为该场景 DEM 网格高程的总体标准差。最后两列取巡检权重的两个端点。

{scene_table(cov, ga)}

### 未达标原因

{failure_notes(cov, ga)}

生成覆盖航线 {cov.energy_wh.count()}/{len(cov)} 条，巡检回路 {ga.energy_wh.count()}/{len(ga)} 条。超预算航线保留为单架次样本，未作多架次拆分。

## 实验设置与论文差异

- 场景使用 {scene['width']} × {scene['height']} m 合成光伏场，DEM 步长 {scene['dem_step_m']} m，固定种子 {seed_list}。每个种子确定地形、故障点、基元选种和 GA 随机序列。相同种子下各方法共用地形、障碍、禁飞区和起降点。
- 覆盖任务目标离地 {cfg['altitude_m']:g} m，视场 {cfg['hfov_deg']:g}° × {cfg['vfov_deg']:g}°，跨坡弓字形沿东西向扫描，旁向重叠率 {cfg['side_overlap']:.0%}。CAPG 以 {cfg['contour_level_spacing_m']:g} m 等高距提取候选线，按 {cfg['altitude_quantum_m']:g} m 量化海拔。覆盖按 {cfg['coverage_grid_step_m']:g} m 网格有效格心统计，扣除障碍、禁飞区及缓冲区。只有扫描曝光计入覆盖，矩形足迹随离地高度缩放。
- 达标需安全闭合并满足 {energy.battery_wh:g} Wh × {energy.usable_battery_fraction:.0%} 的电量预算。覆盖任务还需达到覆盖目标，巡检任务要求每个点恰访一次。除起降垂线外，最低地形净空 {cfg['route_clearance_m']:g} m。累计转角对相邻水平航向取最小夹角绝对值求和，纯升降保持前一航向。
- 总航程为三维折线长度，爬升为所有正高差之和。覆盖按连续飞行的正动能增量计费，巡检按独立起步估算。水平与垂直限速分别为 {energy.horizontal_speed_mps:g} m/s 和 {energy.vertical_speed_mps:g} m/s，转弯使用 {energy.turn_power_w:g} W 和 {energy.turn_rate_deg_per_s:g}°/s。规划耗时包括生成航线与几何、能耗核验，排除场景创建与绘图。巡检每个权重计入一次共用矩阵构造和核验时间，GA 求解时间单列。

据《山地无人机能耗感知覆盖双篇精读》第 5.1–5.2 节，Shao 等（IEEE RA-L，2025）使用黄山 20 个 1 km² DSM 地块、50 m 目标离地高度，并以自适应弓字形和 UG-EAC 作对照。笔记摘录的表 IV 记录去 ATSP 能耗增加 52.5%，去量化增加 28.1%。本批高程标准差为 {full.elevation_std_m.min():.1f}–{full.elevation_std_m.max():.1f} m，论文的极缓档为 10–30 m。测试使用固定东西向基线、显式避障转场、OR-Tools 贪心下降及简化的限速和转弯模型。

本批贪心替代 ATSP 后的耗电变化与论文同向，幅度较小。去量化后，平滑合成地形上的扫描爬升增量有限，转场变化也影响总能耗，样本均值呈相反方向。固定水平基元的消融只测量高度恢复及重排的综合影响。缺少相同地形、相同基线和实飞标定，无法据此推算黄山地块或实际飞机的节能比例。

## 复现与数据

在仓库根目录运行，使用 Python {env['python']}、OR-Tools {env['ortools']}，原始批次并发 {env['workers']} 个进程。制图与报告还使用 pandas、NumPy、Matplotlib 和 Markdown。第一条命令读取已保存的配置，另存复跑结果。第二条命令从原始 JSON 重新生成两份 CSV、三张图和报告。

```powershell
python -B -m week06.benchmark --config week06/outputs/results.json --workers {env['workers']} --output week06/outputs/replay.json
python -B -m week06.report
```

比较复跑结果时按种子、方法及权重对齐，核对能耗、几何量、达标标志、访问顺序和逐代最优值。耗时随机器负载变化。原始记录中的 `setup_s`、`solve_s` 和 `elapsed_s` 均以秒为单位。
'''


def render_html(report, title='山地光伏 实验报告'):
    from html import escape
    import markdown

    body = markdown.markdown(report, extensions=['tables', 'fenced_code'])
    body = body.replace('<table>', '<div class="scroll"><table>').replace('</table>', '</table></div>')
    return '''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>''' + escape(title) + '''</title>
<style>
* {box-sizing:border-box}
body {margin:0; background:#fff; color:#253e50; font:16px/1.85 Inter,"Microsoft YaHei",sans-serif}
main {max-width:1170px; margin:auto; padding:48px 4vw 90px}
h1,h2,h3 {line-height:1.4; color:#152f45; margin:1.6em 0 .6em}
h1 {font-size:clamp(27px,4.3vw,42px); margin-top:0; letter-spacing:-.02em}
h1+p {font-size:1.18em; line-height:1.9}
h2 {padding-top:22px; border-top:2px solid #cbdbdf; font-size:1.5em}
h3 {font-size:1.16em}
p,li {max-width:88ch}
li {margin:.6em 0}
ul {padding-left:1.4em}
a,strong {color:#006c63}
a {text-underline-offset:4px}
img {display:block; width:100%; height:auto}
p:has(img) {max-width:none; margin:24px 0}
.scroll,pre {overflow:auto; margin:1.25rem 0}
table {width:100%; white-space:nowrap; border-collapse:collapse; font-size:.88rem; font-variant-numeric:tabular-nums}
td,th {border-bottom:1px solid #d9e4e9; text-align:left; padding:.6em .85em}
th {background:#e4f2f0; color:#174945}
tr:hover td {background:#f4f8fa}
pre,code {font:14px/1.7 "Courier Prime",Consolas,monospace; background:#f1f6f8}
pre {padding:16px}
@media(max-width:640px) {main {padding:28px 18px} body {font-size:15px} h2 {font-size:1.3em}}
@media print {main {padding:0} table {font-size:9px} img,table {break-inside:avoid} pre {white-space:pre-wrap}}
</style>
</head>
<body><main>''' + body + '</main></body>\n</html>\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--folder', type=Path, default=OUTPUT, help='包含 results.json 的实验目录')
    folder = parser.parse_args().folder
    data = json.loads((folder / 'results.json').read_text(encoding='utf-8'))
    cov, ga = frames(data)
    cfg = data['config']['coverage']
    energy = EnergyModelConfig(**cfg['energy'])
    target = 100 * cfg['target_coverage']
    report = build_report(data, cov, ga, energy, target)
    html = render_html(report)
    draw_all(cov, ga, battery_budget_wh(energy), target, folder)
    cov.to_csv(folder / 'coverage.csv', index=False, encoding='utf-8-sig')
    ga.drop(columns=['tour', 'best_history']).to_csv(folder / 'inspection.csv', index=False, encoding='utf-8-sig')
    (folder / 'report.md').write_text(report, encoding='utf-8')
    (folder / 'report.html').write_text(html, encoding='utf-8')
    print(f'Saved {folder / "report.md"} and report.html ({len(cov)} coverage, {len(ga)} GA)')


if __name__ == '__main__':
    main()
