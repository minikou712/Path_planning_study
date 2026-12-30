"""把 20 条 CAPG 任务和一条返航反例制成可离线打开的净空剖面图。"""

import csv
import json
from collections import defaultdict
from hashlib import file_digest, sha256
from pathlib import Path

import rasterio
from rasterio.windows import Window

from week06_5.terrain import RASTER, SHA256
from week07.run import OUTPUT
from week07.terrain import Terrain


def read_csv(file):
    with file.open(encoding='utf-8-sig', newline='') as stream:
        yield from csv.DictReader(stream)


def payload():
    meta = json.loads((OUTPUT / 'metadata.json').read_text(encoding='utf-8'))
    routes = list(read_csv(OUTPUT / 'routes.csv'))
    waypoints = defaultdict(list)
    for row in read_csv(OUTPUT / 'waypoints.csv'):
        waypoints[row['key']].append(row)
    demo = OUTPUT / 'inspection'
    sample = next(read_csv(demo / 'routes.csv'))
    sample['area'] = 'high_01'
    sample_meta = json.loads((demo / 'metadata.json').read_text(encoding='utf-8'))
    with RASTER.open('rb') as stream:
        if file_digest(stream, 'sha256').hexdigest() != SHA256 or meta['raster_sha256'] != SHA256:
            raise ValueError('原始高程与批量结果不匹配')
    sample_csv = Path(__file__).with_name('inspection.csv')
    if (sample['key'] != 'inspection' or sample_meta['clearance_m'] != meta['clearance_m'] or
            sample_meta['raster_sha256'] != SHA256 or
            sample_meta['csv_sha256'] != sha256(sample_csv.read_bytes()).hexdigest()):
        raise ValueError('请先运行 week07.run --csv week07/inspection.csv，净空与主批次保持一致')
    waypoints[sample['key']] = list(read_csv(demo / 'waypoints.csv'))
    windows = {item['area']: item for item in meta['windows']}
    tasks = []
    with rasterio.open(RASTER) as src:
        for summary in [*routes, sample]:
            key = summary['key']
            if key not in waypoints:
                continue
            rows = waypoints[key]
            if len(rows) != int(summary['waypoints']):
                raise ValueError(f'{key} 航点数与汇总不一致')
            item = windows[summary['area']]
            window = Window(item['col'], item['row'], item['cols'], item['rows'])
            grid = Terrain.read(src, window, nonpositive_missing=True)
            positions = grid.pixels([[float(p['longitude']), float(p['latitude'])] for p in rows])
            points = []
            for (x, y), p in zip(positions, rows):
                points.append([round(x, 8), round(y, 8), float(p['altitude_m']),
                               float(p['yaw_deg']), float(p['gimbal_pitch_deg']), int(p['exposure']),
                               float(p['next_min_known_m']) if p['next_min_known_m'] else None,
                               float(p['next_t']) if p['next_t'] else None, p['next_status'],
                               float(p['longitude']), float(p['latitude'])])
            tasks.append(dict(name=summary['area'] if key != 'inspection' else 'inspection',
                              points=points, status=summary['status'], missing=int(summary['missing']),
                              critical=int(summary['critical_index']), home=int(summary['return_from']),
                              minimum=float(summary['min_known_m']), length=float(summary['distance_xy_m']),
                              terrain=grid.z.tolist()))
    if {task['name'] for task in tasks[:-1]} != set(windows):
        raise ValueError('缺少部分地块的航点明细')
    return dict(tasks=tasks, threshold=meta['clearance_m'], routes=len(routes),
                passed=sum(r['status'] == 'pass' for r in routes),
                unknown=sum(r['status'] == 'unknown' for r in routes),
                segments=sum(int(r['segments']) for r in routes),
                waypointCount=sum(len(t['points']) for t in tasks[:-1]))


def main():
    data = payload()
    # GeoTIFF 的缺测像元使用 null，避免浏览器把缺测当成 0 m。
    for task in data['tasks']:
        task['terrain'] = [[None if v != v else int(v) for v in row] for row in task['terrain']]
    packed = json.dumps(data, allow_nan=False, separators=(',', ':'))
    template = Path(__file__).with_name('viewer.html.in').read_text(encoding='utf-8')
    (OUTPUT / 'viewer.html').write_text(template.replace('__DATA__', packed), encoding='utf-8')
    print(f"{len(data['tasks'])} tracks in {OUTPUT / 'viewer.html'}")


if __name__ == '__main__':
    main()
