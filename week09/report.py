"""离线页面嵌入全部预演数据。统计仅使用批次，单独展示两份小样件。"""

import json
from pathlib import Path
from statistics import median


MANUAL = 'https://dl.djicdn.com/downloads/DJI_Mavic_3/20240723/DJI_Mavic_3_User_Manual_v2.3_CHS.pdf'
RELEASE = ('https://terra-1-g.djicdn.com/6189933d30024fc1b331bffe4fe41837/'
           'mavic-3/RN/20260713/DJI_Mavic_3_Release_Notes_CN.pdf')


def _report(payload, rows):
    batch = [r for r in rows if not r['sample']]
    samples = [r for r in rows if r['sample']]
    model = payload['model']
    risks = sorted((r for r in batch if r['direct_below']), key=lambda r: r['direct_min_m'])
    strikes = [r for r in risks if r['direct_min_m'] <= 0]
    minimum = min((r['minimum_m'] for r in batch if r['minimum_m'] is not None), default=None)
    legs = sum(r['legs'] for r in batch)
    local = sum(r['local_landing'] for r in batch)
    blocked = '、'.join(payload['blocked']) or '无'
    lines = [
        '# 黄山普通版御 3 · 离线预演记录', '',
        '[三维回放](replay.html) · [Google Earth 图层](earth_preview.kmz) · [逐任务统计](missions.csv) · [逐段记录](legs.zip)', '',
        f"第 8 周导出的 {len(batch):,} 份模拟闭环覆盖 {len(set(r['area'] for r in batch))} 个地块。"
        f"逐份比对 WPML 的坐标、高度、航速、转弯模式、偏航、云台及拍照顺序。"
        f"总计 {legs:,} 个空中航段和 {sum(r['photos'] for r in batch):,} 次拍照。跳过的源任务为 {blocked}。", '',
        '## 计划与直返情景', '',
        f"计划按直线到点停、原路返回建模，按 {model['clearance_m']:g} m 检查栅格内连续净空。"
        f"最低已知值 {minimum} m，低于阈值 {sum(r['below'] for r in batch):,} 段，无法确认 {sum(r['unknown'] for r in batch):,} 段。"
        f"按相邻航段的水平航迹计算，方向改变至少 90° 的位置有 {sum(r['turn_90_count'] for r in batch):,} 处。"
        '机头按最短弧过渡，航迹折返与机头旋转分别计算。起降垂线单独计入时间和能耗。', '',
        f"提前触发直线返航时，按 WGS84 测地距离分档。超过 50 m 的航点先爬升至相对高度 {model['rth_m']:g} m 或保持更高的当前高度，"
        f"距离大于 5 m 且不超过 50 m 时按当前高度直返。其余 {local:,} 个触发位置按就地降落分支记录，落地区待核验。"
        '场景采用手册的直线返航规则，假设能升至设定高度。设备端实际设定、失联后的轨迹回溯、动态避障与高级智能返航待验证。', '',
        f"在 {legs-local:,} 个水平直返情景中，{sum(r['direct_below'] for r in batch):,} 个低于净空阈值，"
        f"{sum(r['direct_unknown'] for r in batch):,} 个无法确认。共 {len(risks)} 个闭环至少有一处不足，"
        f"其中 {len(strikes)} 个闭环的假设航段接触或穿过地表。相同地点的去程、返程按两个触发时刻统计。", '',
    ]
    if risks:
        lines.extend(['### 直返最低净空最小的闭环（最多列出 10 个）', '',
                      '| 地块 | KMZ | 触发航点（0 起） | 计划最低 m | 直返最低 m | 不足次数 |',
                      '| --- | --- | ---: | ---: | ---: | ---: |'])
        for r in risks[:10]:
            lines.append(f"| {r['area']} | {Path(r['file']).name} | {r['direct_index']} | {r['minimum_m']} | "
                         f"{r['direct_min_m']} | {r['direct_below']} |")
        lines.append('')
    lines.extend(['## 实体障碍物与离线绕行', ''])
    if payload['obstacleMargin'] is None:
        lines.append('本批次没有现场障碍物图层，全部实体避障状态为 unchecked。地形净空只描述航迹与 DSM 的垂直高差。')
    else:
        source = '模拟' if payload['simulated'] else '导入的'
        lines.append(f"{source}障碍物图层，表面缓冲 {payload['obstacleMargin']:g} m。批次计划航段冲突 "
                     f"{sum(r['obstacle_hits'] for r in batch)} 次，起降垂线冲突 "
                     f"{sum(bool(r['vertical_obstacle_ids']) for r in batch)} 个闭环，提前返航冲突 "
                     f"{sum(r['direct_obstacle_hits'] for r in batch)} 次。"
                     f"{sum(r['detour_status'] == 'candidate' for r in batch)} 个闭环生成局部候选。"
                     'no_hit 仅表示未触碰输入图层中的对象。候选只用于离线预演，仍须独立核对提前返航。')
    demo = payload['demo']
    if demo:
        before = demo['summary']
        lines.extend(['', f"独立模拟对照在 7 点拍照样件上加入两根支架和一条模拟线缆，缓冲 {demo['margin']:g} m。"
                      f"地形最低净空 {before['minimum_m']:.2f} m，原路径仍有 {before['obstacle_hits']} 个航段触及线缆缓冲区。"
                      '此对照独立于黄山批次统计。'])
        if 'detour' in demo:
            after = demo['detour']['summary']
            lines.append(f"候选保留 {after['photos']} 个拍照动作，增加 {after['points'] - before['points']} 个无拍照航点。"
                         f"计划航段冲突降至 {after['obstacle_hits']} 次，距障碍物表面最近 {demo['detour']['gap']:.2f} m。"
                         f"用时由 {before['duration_s']:.2f} 秒变为 {after['duration_s']:.2f} 秒。"
                         f"提前直返仍有 {after['direct_obstacle_hits']} 个触发点存在障碍冲突。")
    lines.extend(['', '## 耗时与电量', '', '| 每个闭环 | 最小 | 中位 | 最大 |', '| --- | ---: | ---: | ---: |'])
    for key, label in [('duration_s', '预计用时 s'), ('distance_m', '含垂直起降的里程 m'),
                       ('climb_m', '累计上升 m'), ('energy_wh', '耗电 Wh'), ('battery_pct', '标称电量占比 %')]:
        values = [r[key] for r in batch]
        lines.append(f'| {label} | {min(values):.2f} | {median(values):.2f} | {max(values):.2f} |')
    lines.extend(['', '两份独立小样件单列如下。', '',
                  '| 样件 | 航点 | 拍照 | 预计用时 s | 耗电 Wh | 电量占比 % |', '| --- | ---: | ---: | ---: | ---: | ---: |'])
    for r in samples:
        lines.append(f"| {r['file']} | {r['points']} | {r['photos']} | {r['duration_s']:.2f} | "
                     f"{r['energy_wh']:.2f} | {r['battery_pct']:.2f} |")
    lines.extend(['', '## 计算条件与待核验项', '',
        f"- 每段使用自己的模拟起飞地表作为零点。按 {payload['speed']:g} m/s 的三维航速上限、"
        f"{model['accel_mps2']:g} m/s² 对称加减速、爬升和下降各 {model['climb_mps']:g}、{model['descent_mps']:g} m/s 估计。"
        f"偏航上限 {model['yaw_dps']:g}°/s，与运动并行。云台从水平起算，按 {model['pitch_dps']:g}°/s 调姿。"
        f"每点停稳 {model['settle_s']:g} s，拍照再加 {model['photo_s']:g} s。末点回到起点上空后垂直降落。",
        f"- 普通版标称电池 {model['battery_wh']:g} Wh、无风悬停 {model['hover_min']:g} 分钟、起飞质量 {model['mass_kg']:g} kg。"
        f"以悬停等效功率乘任务时长，另加累计爬升势能除以假设效率 {model['climb_efficiency']:g}。"
        '未计风、海拔、温度、电池衰减等差异，留待外场记录校准。',
        '- ' + payload['zoneNote'] + ' 现场线缆、组件、实际起降面与障碍物尚待核实。原始 AW3D30 采样约 30 m。',
        '- Google Earth 文件使用相对地表高度，叠加当地底图时地形可能有差异。净空依据原始 DSM 计算。设备端打开、实飞动作和 Google Earth Pro 客户端显示待核验。',
        '- 大疆资料记录了航点飞行、直线返航和任务库功能。所查资料未确认普通版 DJI Fly 提供整条外部 KMZ 的设备仿真。当前预演使用项目运动模型。'
        f'[用户手册第 16–18、30–33、76–78 页]({MANUAL}) · [2026 年 7 月发布记录]({RELEASE})',
        '', '逐航段表中 start 和 end 为 KMZ 内部索引，source_index 为原始航点索引。minimum_t 与 direct_t 为相应航段最低点的进度比例。'
        'direct_status 对应该行起点触发直返，zone 与 direct_zone 记录禁飞区交叠状态。每段末点为相同的空中起点。', ''])
    return '\n'.join(lines)


def render(payload, summaries, dest, zones_path):
    if zones_path:
        hits = sum(r['zone_hits'] or 0 for r in summaries if not r['sample'])
        direct_hits = sum(r['direct_zone_hits'] or 0 for r in summaries if not r['sample'])
        payload['zoneNote'] = (f'按 {zones_path.name} 全高度禁飞区核验。计划触及 {hits} 段，'
                               f'直返触及 {direct_hits} 次。')
    else:
        payload['zoneNote'] = '缺少现场禁飞区图层，空域状态未核验。'
    template = Path(__file__).with_name('viewer.html.in').read_text(encoding='utf-8')
    packed = json.dumps(payload, allow_nan=False, separators=(',', ':')).replace('<', r'\u003c')
    (dest / 'replay.html').write_text(template.replace('__DATA__', packed), encoding='utf-8')
    (dest / 'report.md').write_text(_report(payload, summaries), encoding='utf-8')
