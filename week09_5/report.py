"""汇总逐航段数据；失败项不补零，配对节能只在共同合格集计算。"""

import json
from pathlib import Path
from statistics import mean

from markdown import markdown

from week09_5.figures import LABELS, draw
from week09_5.flight import LEVELS
from week09_5.planning import METHODS
from week09_5.returns import STRATEGIES
from week09_5.scene import BUFFERS


def avg(rows, key):
    return mean(row[key] for row in rows)


def table(header, rows):
    lines = [header, ['---'] + ['---:'] * (len(header) - 1), *rows]
    return '\n'.join('| ' + ' | '.join(map(str, line)) + ' |' for line in lines)


def passed(rows):
    return [r for r in rows if r['status'] == 'pass']


def avoidance_table(rows):
    data = []
    for method in METHODS:
        group = [r for r in rows if r['method'] == method]
        found = [r for r in group if 'points' in r]
        metrics = [f'{avg(found, k):.2f}' if found else '—'
                   for k in ('points', 'turns', 'distance_m', 'climb_m', 'energy_wh', 'missed', 'coverage_pct')]
        data.append([LABELS[method], len(found), sum(r['valid'] for r in found), len(passed(group)), *metrics])
    return table(['方法', '有路径', '几何通过', '含点数通过', '航点', '转弯', '航程 m', '爬升 m', 'Wh',
                  '漏拍', '足迹 %'], data)


def return_table(rows, triggers):
    data = []
    for method in STRATEGIES:
        all_rows = [r for r in rows if r['strategy'] == method]
        focus = [r for r in triggers if r['strategy'] == method]
        data.append([LABELS[method], sum(r['valid'] for r in focus), len(passed(focus)),
                     sum(r['valid'] for r in all_rows), len(passed(all_rows)),
                     sum(r['status'] == 'invalid' for r in all_rows),
                     sum(r['status'] == 'no_path' for r in all_rows)])
    return table(['策略', '指定点几何通过', '指定点含预算', '全点几何通过', '全点含预算', '全点冲突', '全点无解'], data)


def margin_table(rows):
    data = []
    for value in BUFFERS:
        group = [r for r in rows if r['buffer_m'] == value and r['method'] == 'theta' and r.get('valid')]
        data.append([value, len(group), len(passed(group)), f"{avg(group, 'distance_m'):.2f}",
                     f"{avg(group, 'energy_wh'):.3f}", sum(r['missed'] for r in group),
                     f"{avg(group, 'coverage_pct'):.3f}"])
    return table(['缓冲 m', '几何通过', '含点数通过', '平均航程 m', '平均 Wh', '合计漏拍', '平均足迹 %'], data)


def battery_table(rows):
    data = []
    for level in LEVELS:
        group = [r for r in rows if r['initial_pct'] == level]
        flown = [r for r in group if r['decision'] != 'no_launch']
        complete = sum(r['decision'] == 'complete' for r in flown)
        data.append([f'{level}%', complete, len(flown) - complete, len(group) - len(flown),
                     f"{min(r['landed_pct'] for r in flown):.2f}" if flown else '—',
                     f"{avg(flown, 'coverage_pct'):.2f}" if flown else '—'])
    return table(['初始电量', '完成去程', '提前返航', '禁止起飞', '最低落地 %', '平均足迹 %'], data)


def render(folder, scenes, tables):
    focus = min(scenes, key=lambda s: s['previous_min_m'])
    case = focus['case']
    avoid, returns = tables['avoidance'], tables['returns']
    battery, checks = tables['battery'], tables['thresholds']
    triggers = [r for r in returns if r['previous_trigger']]
    selected = {r['strategy']: r for r in triggers if r['case'] == case}
    rows = [r for r in avoid if r['buffer_m'] == 3]
    direct = [r for r in rows if r['method'] == 'direct']
    theta = [r for r in rows if r['method'] == 'theta']
    pair = {k: {r['case']: r for r in passed(triggers) if r['strategy'] == k} for k in ('retrace', 'spatial')}
    common = pair['spatial'].keys() & pair['retrace'].keys()
    retrace, spatial = [mean(group[k]['energy_wh'] for k in common) for group in pair.values()]
    full = [r for r in battery if r['initial_pct'] == 100]
    example = next(r for r in battery if r['case'] == case and r['initial_pct'] == 35)
    failures = [r for r in returns if r['strategy'] == 'spatial' and r['status'] != 'pass']
    fallback = {(r['case'], r['step']): LABELS.get(r['strategy'], '无可行返航') for r in checks}
    missed = sum(r['missed'] for r in theta)
    draw(folder, focus, rows, triggers, selected)
    report = f"""# 山地光伏场三维避障与安全返航

黄山 AW3D30 公开地表 · 模拟障碍 · 普通版御 3 离线实验 · 第 9.5 周

在 {len(scenes)} 条压力样本中，3 m 缓冲的 Theta* 去程配原路返航均通过连续几何检查，{len(passed(theta))} 条符合 99 点预算。按各去程末点重新选择合格返航路线后，满电模拟有 {sum(r['decision'] == 'complete' for r in full)} 条能完成去程并返航。原计划 {sum(r['photos'] for r in direct)} 次曝光，避障后漏拍 {missed} 次。

![六种避障方案和四种返航方案通过数](comparison.png)

## 山脊案例 · {case}

第 {focus['trigger_index']} 号原航点触发。升至起飞点上方 120 m 后直返，最低净空 {selected['fixed']['minimum_m']:.2f} m。三维绕行后最低净空 {selected['spatial']['minimum_m']:.2f} m，高于仿真门槛 {selected['spatial']['minimum_m'] - 25:.2f} m。含垂降的预计返航用电从原路的 {selected['retrace']['energy_wh']:.2f} Wh 降至 {selected['spatial']['energy_wh']:.2f} Wh。仿地直返在高度约束内未找到可行路径。

![返航路径俯视图和两条高程剖面](ridge.png)

## 避障代价与漏拍

同一条原始去程保留首点、折返点和第 9 周风险触发点。每种方法只替换冲突段，新增中间点关闭相机。其余落入缓冲区的原点跳过并记录索引，跳过的曝光计为漏拍。返程沿候选去程反向飞行。单列点数约束以显示几何可行方案的代价。

{avoidance_table(rows)}

表中后七列是有路径样本均值，含超点数路径。直接飞行保留原动作作反事实基线，合计 {sum(r['conflicts'] for r in direct)} 个冲突航段。各法有路径的样本数不同，水平绕障只试两侧平移，面对长跨线和杆塔组合经常失败。无解记录留空。转弯按相邻空中航段的三维夹角 ≥ 30° 计，含折返。

垂直与水平方法按 1 m 递增，最多抬升或横移 40 m。3D A*、Theta* 用 3 m 六邻接格网，目标附近连接精确终点，每段最多扩展 1,600 点。Theta* 允许父节点视线跳接。RRT* 迭代 320 次，步长 4 m，重连半径 8 m，目标邻域 6 m，目标偏置 15%，采样盒由两端包围盒外扩 20 m。每条边均连续判交。固定随机种子只衡量这一轮采样表现。

### 增大模拟障碍缓冲的代价

{margin_table(avoid)}

上表固定使用 Theta* 和原路返回。缓冲加大时，更多受阻曝光点被移除，停稳和拍照用时也随之减少。耗电变化同时受绕行和漏拍影响。足迹沿用第 6.5 周的 2 m 网格、实际离地高度与 60° × 45° 轴对齐矩形，分母为每个原分段的曝光并集。只衡量几何足迹保留，未模拟遮挡、影像质量或实际组件覆盖。

## 四种返航策略

以 3 m 缓冲的 Theta* 去程为共同前缀。指定点取各分段第 9 周直返净空最低的原航点。全点含去程首点、绕行新增点及末点，共 {len(checks)} 个触发位置，独立评估 {len(returns)} 条返航情景。

{return_table(returns, triggers)}

定高直返统一升至相对 120 m 后直飞并垂降。第 9 周手册情景在近距离有保持当前高度或就地降落分支，两周统计口径不同。原路返回沿已走过的轨迹逆行。仿地直返沿水平弦每 ≤ 12 m 采样，按地表 + 30 m 抬高并简化，最后检查障碍。三维绕障在弦长的 1/4、1/2、3/4 处采样横向偏移及高度层，允许跨截面直连，用 Wh 代价在可见图搜索。无解只表示当前策略与搜索范围内未找到路径。

在原路与三维两法均合格的 {len(common)} 个指定点上，平均返航用电由 {retrace:.2f} Wh 降至 {spatial:.2f} Wh，按总用电计算减少 {(1-spatial/retrace)*100:.1f}%。独立三维策略未通过的 {len(failures)} 个位置及实际选择为 {'、'.join(r['case'] + ' 第 ' + str(r['step']) + ' 点用' + fallback[r['case'],r['step']] for r in failures)}。点号从 0 起，使用避障后的索引。

## 电量触发与提前返航

每个航点完成动作后，先排除几何不合格、无解或去程加返航超过 99 点的路线，再按含垂降电量择优。立即返航最低电量为 20% + 100 × 返航 Wh / 77。继续飞行需要覆盖下一段、到点动作、从下一点返航和 20% 预留。若下一点无可行返航或电量不足，在当前点返回。首点的起飞、动作和落地预算不足时禁止起飞。

{battery_table(battery)}

完成去程包含已跳过受阻曝光点的情况。以 {case} 初始 35% 为例，第 {example['step']} 点剩余 {example['remaining_pct']:.2f}%，当前返航门槛 {example['trigger_pct']:.2f}%，继续需 {example['continue_pct']:.2f}%，选择{LABELS[example['strategy']]}，预计落地 {example['landed_pct']:.2f}%。

## 数据与边界

- 从第 9 周 1,176 条普通版御 3 分段中，按地块选择有直返记录、至少 3 次曝光且最小直返净空最低的一条，补齐所有触地案例。共 {len(set(s['window']['area'] for s in scenes))} 个地块，high_05 两段，low_04 因缺测未纳入。这组定向压力样本不能推算全场事故率。
- 真实输入为约 30 m 的黄山 DSM。与原始 WPML 核验过的 CAPG 航迹、起降位置均为模拟。按第 6.5 周米制地块尺寸换算栅格坐标，x 向东、y 向南，高程沿用原图基准。每段逐格解析求双线性表面的最小净空，缺测拒绝通过。空中净空 ≥ 25 m，相对起飞点高度 2–120 m。起降垂线检查障碍，豁免空中净空门槛。
- 种子从 42 递增，每段有意加入一跨下垂电缆、两座支塔、近曝光点的立杆、8 棵树、2 栋建筑和 4 组光伏板。线缆、塔、树与立杆按三维胶囊体，建筑与板组按各轴外扩的闭盒处理，接触边界算冲突。现场实体、空域、动态障碍、定位误差、风和设备实际转弯仍待核验。
- 速度 3 m/s，停稳 0.5 s，拍照 1 s，按第 9 周加减速及偏航、云台约束模拟。完整闭环返程沿用原姿态，独立返航保持触发时姿态。耗电按 77 Wh / 40 min 悬停等效功率加爬升势能估计。仅在航点判断电量，20% 为实验参数。现场续航、DJI Fly 执行和机载自主返航能力未经验证。

## 复核数据

[场景与参数](scenes.json) · [去程、地表与返航折线](paths.zip) · [避障对照](avoidance.csv) · [四法返航](returns.csv) · [逐点电量门槛](thresholds.csv) · [电量情景](battery.csv)

按 case 关联文件。路径包的 outbound 用缓冲值和方法名索引，闭环附加去程倒序并去除重复折返点。returns 按 3 m Theta* 去程的 step 索引。index 为原分段航点号，−1 表示新增点。路径包保存空中段，起降按 origin_m 垂直连接。valid 只描述几何复核，status 为 pass 时同时符合点数预算。required_start_pct 含已用电量，continue_pct 表示该点继续飞行所需的剩余电量。
"""
    report = report.replace('*', r'\*')
    (folder / 'report.md').write_text(report, encoding='utf-8')
    body = markdown(report, extensions=['tables'])
    body = body.replace('<table>', '<div class="scroll"><table>').replace('</table>', '</table></div>')
    template = Path(__file__).with_name('report.html.in').read_text(encoding='utf-8')
    widget = dict(focus=case, labels=LABELS, battery=battery, checks=checks)
    before, after = body.split('<h2>电量触发与提前返航</h2>')
    before = before.replace('</h1>', '</h1><a class="jump" href="#battery">查看分段电量预演 ↓</a>')
    page = template.replace('BEFORE_PANEL', before).replace('AFTER_PANEL', after)
    page = page.replace('DATA_HERE', json.dumps(widget, ensure_ascii=False, allow_nan=False))
    (folder / 'report.html').write_text(page, encoding='utf-8')
