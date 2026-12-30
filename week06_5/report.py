"""读取已复核的黄山航迹和 CSV，生成报告及三张图。"""

import json

import pandas as pd

from week06.report import mean_sd, render_html, table
from week06_5.figures import BANDS, NAMES, by_band, change, draw
from week06_5.terrain import METRICS, OUTPUT, REPOSITORY, REVISION


def reference_table(ref):
    rows = []
    for method in ['capg', 'grid', 'grid60', 'adaptive', 'greedy', 'unquantized']:
        records = ref[ref.method == method]
        label = '网格 90°（默认）' if method == 'grid' else NAMES[method]
        rows.append([label, mean_sd(records.energy_wh), f'{records.coverage_pct.mean():.2f}%',
                     f'{(records.coverage_pct >= 97).sum()}/20', f'{records.distance_m.mean()/1000:.2f}',
                     f'{records.climb_m.mean():.0f}', f'{records.elapsed_s.mean():.2f}'])
    return table(['公开脚本及视场对照', '模型能耗 (Wh)', '原生覆盖率', '达到 97%', '航程 (km)', '爬升 (m)', '规划 (s)'], rows)


def matched_table(matched):
    rows = []
    for target, group in matched.groupby('target_pct'):
        means = group.groupby('method').mean(numeric_only=True)
        rows.append([f'{target:.0f}%', *(f'{means.energy_wh[m]:.1f}' for m in ('capg', 'grid', 'adaptive')),
                     f'{means.coverage_pct.capg:.2f}% / {means.coverage_pct.grid:.2f}%',
                     *(f'{-change(group, "capg", m).mean():.2f}%' for m in ('grid', 'adaptive')),
                     f'{(group[group.method == "capg"].extra_shots > 0).sum()}/20'])
    return table(['覆盖目标', 'CAPG (Wh)', '网格 (Wh)', '弓字形 (Wh)', '实得覆盖 · CAPG / 两基线',
                  '相对网格节能', '相对弓字形节能', 'CAPG 补扫地块'], rows)


def terrain_table(at98):
    grid = by_band(at98, 'grid')
    adaptive = by_band(at98, 'adaptive')
    no_turn = by_band(at98, 'adaptive', 'week06_no_turn_wh')
    with_turn = by_band(at98, 'adaptive', 'week06_wh')
    rows = []
    for band, label in BANDS.items():
        subset = at98[at98.band == band]
        sigma = subset.sigma_m
        rows.append([label, f'{sigma.min():.3f}–{sigma.max():.3f}',
                     *(f'{series[band]:.2f}%' for series in (grid, adaptive, no_turn, with_turn))])
    return table(['地形', '样本 σ (m)', '作者模型 / 网格', '作者模型 / 弓字形',
                  '第 6 周去转弯项 / 弓字形', '第 6 周含转弯项 / 弓字形'], rows)


def ablation_table(ref, at98):
    rows = []
    for label, data, methods in [('公开脚本', ref, ('greedy', 'unquantized')),
                                 ('统一 98%', at98, ('q1', 'q10', 'smooth', 'unquantized', 'bilinear'))]:
        for method in methods:
            delta = change(data, method, 'capg')
            records = data[data.method == method]
            rows.append([label, NAMES[method], f'{records.energy_wh.mean():.2f}',
                         f'{delta.mean():+.2f}%', f'{delta.std():.2f}%',
                         f'{(delta > 1e-7).sum()} / {(delta.abs() <= 1e-7).sum()} / {(delta < -1e-7).sum()}',
                         f'{records.climb_m.mean():.0f}', f'{records.z_accel_wh.mean():.2f}'])
    return table(['对照组', '改动', '能耗 (Wh)', '配对变化', '标准差', '增 / 平 / 降',
                  '爬升 (m)', '垂直加速 (Wh)'], rows)


def build_report(ref, matched, at98):
    full = ref[ref.method == 'capg']
    capg = at98[at98.method == 'capg']
    adaptive = at98[at98.method == 'adaptive']
    grid_saving = -change(ref, 'capg', 'grid60')
    common_grid = -change(at98, 'capg', 'grid')
    common_lawn = -change(at98, 'capg', 'adaptive')
    nearest = at98[at98.method == 'unquantized']
    fixed = 100 * (1 - nearest.fixed_linear_wh / nearest.energy_wh)
    low_relief = by_band(at98, 'adaptive', 'week06_wh')['minimal']
    turn_saving = -change(at98, 'capg', 'adaptive', 'week06_wh')
    no_turn = -change(at98, 'capg', 'adaptive', 'week06_no_turn_wh')
    exceptions = '、'.join(f'{r.area}（{r.coverage_pct:.2f}%）' for r in full.itertuples() if r.coverage_pct < 98)
    return f'''# 黄山 CAPG 复现实验 · 第 6.5 周

**统一 98% 覆盖目标后，CAPG 相对均匀网格平均节能 {common_grid.mean():.2f}%，相对自适应弓字形节能 {common_lawn.mean():.2f}%。** 两项比较中分别有 {(common_grid > 0).sum()}/20、{(common_lawn > 0).sum()}/20 个地块更省电。极缓地形的结果对转弯计费很敏感，去量化的结果对高程插值方式很敏感。

20 个黄山 AW3D30 地块，{len(ref) + len(matched)} 条闭合模拟航迹。作者默认设置 100 条、仅调整网格视场 20 条、三档覆盖目标 180 条、其余消融 100 条。每个地块、每项设置各求解一次。正文能耗均为模型估算。百分比先在同一地块配对，再等权平均，± 表示地块间样本标准差。

[逐航迹指标 CSV](metrics.csv) · [地块坐标与来源](areas.json) · [实验配置](settings.json) · [地表与航迹归档 NPZ](tracks.npz)

## 论文的 35.4% 在什么条件下出现？

作者仓库列出的平均节能率为 35.4%，平均覆盖率为 98.3%。直接运行公开脚本得到 CAPG 平均覆盖率 **{full.coverage_pct.mean():.2f}%**，每千米三维航程平均消耗 {(1000 * full.energy_wh / full.distance_m).mean():.2f} Wh。然而默认均匀网格的覆盖率只有 {ref[ref.method == 'grid'].coverage_pct.mean():.2f}%，此时 CAPG 对它的能耗优势仅 {-change(ref, 'capg', 'grid').mean():.2f}%。两者完成的覆盖任务差异很大。[作者仓库与性能摘要]({REPOSITORY}/tree/{REVISION})

{reference_table(ref)}

公开网格脚本在局部变量里设置水平视场 90°，另两种方法为 60°。网格间距取两维足迹均值的 70%。90° 时算得 49.50 m，超过短边足迹 41.42 m，曝光点之间会漏扫。**仅把网格视场设为 60°**，间距变为 34.70 m，重规划后网格覆盖率回到 97.10%，CAPG 相对它的配对节能率为 **{grid_saving.mean():.2f}%**。该结果与 35.4% 接近，差 {grid_saving.mean()-35.4:+.2f} 个百分点。论文发表时的完整运行配置仍待确认。[网格脚本]({REPOSITORY}/blob/{REVISION}/square_grid_tsp_planning.py#L86) · [CAPG 脚本]({REPOSITORY}/blob/{REVISION}/contour_path_generator.py#L23)

按精读笔记表 III，极缓和高起伏档对网格分别节能 23.5% 和 43.4%。本次 60° 单参数对照结果为 {by_band(ref, 'grid60')['minimal']:.2f}% 和 {by_band(ref, 'grid60')['high']:.2f}%。若直接用全组能耗均值之比计算，整体节能率为 {100*(1-full.energy_wh.mean()/ref[ref.method == 'grid60'].energy_wh.mean()):.2f}%，与上面的逐地块统计有差别。

作者脚本中，CAPG 用整条航迹的采样点算覆盖，基线按各自选出的航点算覆盖，且采用固定足迹。CAPG 生长目标为 98%，最终低于该值的地块有 {exceptions}。表中保留全部航迹。耗时为本机并行运行的单任务墙钟时间，含基元生成、求解和结果写入，排除输入地形准备与模块加载。作者 ATSP 和网格使用 60 s 引导局部搜索，重复求解会受负载影响。

## 统一相机与曝光规则后重新规划

统一目标离地 50 m，视场 60° × 45°。在同一地表上从同一角点出发并闭合。三种方法都只把指定曝光点计入覆盖，按双线性地表估计实际离地高度，缩放固定方向的下视矩形足迹。每个地块用同一个约 2 m 等面积格心网格验收。总能耗含转场和返航。

{matched_table(matched)}

[![三档覆盖目标和分地形节能率](savings.png)](savings.png)

在 98% 目标下，CAPG 估计能耗为 {mean_sd(capg.energy_wh)} Wh。按实际覆盖公顷数折算，相对网格和弓字形分别节省 {-change(at98,'capg','grid','wh_per_ha').mean():.2f}% 和 {-change(at98,'capg','adaptive','wh_per_ha').mean():.2f}%。CAPG 平均爬升 {capg.climb_m.mean():.0f} m，弓字形为 {adaptive.climb_m.mean():.0f} m。两者平均累计转角分别为 {capg.turn_deg.mean():,.0f}° 和 {adaptive.turn_deg.mean():,.0f}°。

[![极缓与高起伏地块的网格、弓字形和 CAPG 航迹](routes.png)](routes.png)

### 统一实验中的实现选择

- 网格与弓字形根据目标覆盖率重算居中矩形的边界和曝光位置。采用 30% 标称重叠率，网格以两维平均足迹布点并做有向能耗排序，弓字形分别评估沿 X、Y 方向扫描的完整回路，取耗电更低的一条。两种基线留出的余量集中在边缘。
- CAPG 每次按对应目标重新生长等高线，固定随机种子 42。按统一曝光格网截断达到目标的末段，未达标时在能覆盖最多漏扫格心的位置增配曝光，再求解方向与顺序。等高距 5 m，生长步长参数 10 m。三种方法允许漏扫的位置可能不同。
- 补充实验采用 OR-Tools 的 PATH_CHEAPEST_ARC 和 GREEDY_DESCENT，以端点间水平和升降能耗排序，基元加入自身遍历代价。转场每隔至多 10 m 仿地插点。完整回路统一交给作者的 UAVEnergyModel 复算，Wh 为焦耳除以 3600。上述调整同时影响路径和计分，原生组与统一组的差值不能单独归因于视场。

## 极缓地形为何可能出现反例？

下表均为 98% 目标下的配对节能率。斜线后是比较基线，负值代表 CAPG 更费电。后两列固定航迹，只在第 6 周模型内开关转弯功耗。

{terrain_table(at98)}

作者模型分别累计水平、垂直位移与加速功耗，水平速度 5 m/s，上升 3 m/s，下降 2 m/s，并按航向夹角缩放水平加速项。第 6 周模型按水平与垂直限速所需时长的较大值计费，另以 600 W、45°/s 估算转弯。两种模型是对同一航迹的独立评估。[作者能耗模型]({REPOSITORY}/blob/{REVISION}/uav_energy_model.py)

第 6 周模型加入转弯项后，CAPG 相对弓字形的整体节能率从 {no_turn.mean():.2f}% 变为 {turn_saving.mean():.2f}%。极缓档变为 **{low_relief:+.2f}%**，其中 {(turn_saving[turn_saving.index.str.startswith('minimal')] < 0).sum()}/5 个地块更耗电。各档样本取自高程标准差靠近分档上限的候选地块，无法从中拟合通用的地形切换阈值。

## 转场优化和高度量化的作用

变化率以同一地块、同组完整 CAPG 为分母，正值为额外耗电。精读笔记表 IV 中，贪心替代 ATSP 为 +52.5%，去高度量化为 +28.1%。本次直接运行作者两个消融脚本得到 **{change(ref, 'greedy', 'capg').mean():+.2f}%** 和 **{change(ref, 'unquantized', 'capg').mean():+.2f}%**。贪心版本先按基元自身能耗确定方向，再找最近的有向转场，因而同时影响选向和排序。

{ablation_table(ref, at98)}

[![转场排序、量化容差、平滑与转弯计费的影响](ablation.png)](ablation.png)

### 去量化结果为何与第 6 周不同？

作者的去量化脚本在每个等高线点上选择最近的插值格点取高。格点通常偏离等高线，沿线逐点取值容易产生上下跳动。本次将取高方法换为双线性插值，并保持同一个高程面和候选等高线。由于等高线本身就是从该高程面提取的，插值后扫描高度天然接近等高线高度。[作者去量化实现]({REPOSITORY}/blob/{REVISION}/contour_path_generator_no_quantization.py#L360)

- **重新规划并满足 98% 覆盖目标**。最近格点去量化相对完整 CAPG 为 {change(at98, 'unquantized', 'capg').mean():+.2f}%，双线性去量化为 {change(at98, 'bilinear', 'capg').mean():+.2f}%。基元、补扫和顺序根据实际覆盖重算。
- **固定同一条去量化航迹**。保留平面轨迹、曝光顺序和转场，只改曝光点高程，平均爬升从 {nearest.climb_m.mean():.0f} 降至 {nearest.fixed_linear_climb_m.mean():.0f} m，平均能耗从 {nearest.energy_wh.mean():.1f} 降至 {nearest.fixed_linear_wh.mean():.1f} Wh，配对节能 {fixed.mean():.2f}%。其中 {(nearest.fixed_linear_pct < 98).sum()} 条低于 98%，最低 {nearest.fixed_linear_pct.min():.3f}%，故这一项只用于定位原因。

这说明公开模型下的量化收益高度依赖取高方法。第 6 周采用连续合成地形，两次实验的差异还涉及地形、基线与能耗模型。5 m 量化容差调到 10 m 后，多数路线能耗相同。对基元内部平面点应用一次权重 1∶2∶1 的平滑，保留端点，累计转角平均减少 {-change(at98, 'smooth', 'capg', 'turn_deg').mean():.2f}%，配对能耗变化 {change(at98, 'smooth', 'capg').mean():+.2f}%。

## 数据来源与适用范围

- 原论文为 Shao、Mao 与 Xu 的《Energy-Aware UAV Coverage Planning in Mountainous Terrain via Contour-Aligned Path Generation》，IEEE RA-L，2025。对照数字来自作者 README 与本项目《山地无人机能耗感知覆盖双篇精读》第 5.2 节的表 III、IV 摘录。[论文 DOI](https://doi.org/10.1109/LRA.2025.3621932) · [作者提交]({REPOSITORY}/commit/{REVISION})
- 使用作者仓库 Data/AW3D30huangshan.tif，WGS84，6309 × 4172 像元。用 Rasterio 读图，按作者脚本的参考纬度球面距离、四分之一窗口步长、高程标准差和平均梯度筛选。按高、中、低、极缓依次取每档标准差最高且中心相距至少 100 原始像素的 5 块。地块由脚本规则重建，论文逐块坐标缺少独立核对依据。[高程数据]({REPOSITORY}/blob/{REVISION}/Data/AW3D30huangshan.tif) · [地块选择脚本]({REPOSITORY}/blob/{REVISION}/extract_task_areas.py)
- 名义 1 km 方窗落在 33 行 × 38 列原始样本上，按中心跨度实际约 955 × 959 m。双线性放大至 165 行 × 190 列，约 5–6 m 间距，原始地表分辨率约 30 m。局部 X 向东、Y 向南。low_04 有 21 个非正高程像元，按公开流程用窗口有效均值填充。剔除此地块，98% 目标下对网格、弓字形的节能率分别为 {common_grid.drop('low_04').mean():.2f}%、{common_lawn.drop('low_04').mean():.2f}%。
- 本次只评估地表覆盖。航迹从空中起点闭合，尚未加入光伏组件、线缆与禁飞区，亦未分架次。能耗由仿真计算，尚缺现场标定。归档中最小离地高度只检查航点，连续航段安全与组件成像质量仍需另外核验。

## 如何复核

CSV 中 `reference` 保留原生覆盖率，`grid60` 是单参数对照。`matched` 是统一相机与目标重规划，`coverage_pct` 只统计扫描。`all_points_pct` 假设每个航迹采样点均曝光，仅供诊断。`fixed_linear_*` 只出现在固定顺序取高诊断的 20 行。`elapsed_s` 记录本机运行时长，统一组计至生成回路为止。

NPZ 内用 CSV 的 `key` 读取 N × 3 米制航迹，统一组追加 `_shots` 可取曝光索引，直接按 `area` 读取地表高程数组。`records` 保存原始时长、覆盖率和分组信息。项目根目录执行下列命令可以核对归档与 CSV 并重新制图，环境与完整重跑步骤见 README 第 9 节。

```powershell
python -B -m week06_5.evaluate --verify
python -B -m week06_5.report
```
'''


def main():
    info = json.loads((OUTPUT / 'areas.json').read_text())
    dimensions = pd.DataFrame(info['areas'])[['area', 'width_m', 'height_m']]
    metrics = pd.read_csv(METRICS).merge(dimensions, on='area', validate='many_to_one')
    ref = metrics[metrics.suite == 'reference']
    matched = metrics[metrics.suite == 'matched']
    at98 = matched[matched.target_pct == 98]
    report = build_report(ref, matched, at98)
    draw(ref, matched, at98)
    html = render_html(report, title='黄山 CAPG 复现实验')
    (OUTPUT / 'report.md').write_text(report, encoding='utf-8')
    (OUTPUT / 'report.html').write_text(html, encoding='utf-8')
    print(f'{len(ref)} reference, {len(matched)} matched, saved {OUTPUT}')


if __name__ == '__main__':
    main()
