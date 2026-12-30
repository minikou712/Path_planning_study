"""从第 8 周 Mavic 3 KMZ 与原始黄山 GeoTIFF 生成离线预演、逐段记录与 Google Earth 图层。"""

import argparse
import csv
from dataclasses import asdict
from hashlib import file_digest, sha256
from io import TextIOWrapper
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

import rasterio
from rasterio.windows import Window

from week06_5.terrain import RASTER, SHA256
from week07.terrain import Terrain
from week08.missions import checked_points, closed_segment, read_routes
from week08.run import BASE as WEEK08, SAMPLE, SOURCE
from week08.verify import verify_kmz
from week08.wpml import RELATIVE, WPML, Settings
from week09.earth import EarthPreview
from week09.flight import Model, rehearse, zone_rings
from week09.obstacles import Obstacles
from week09.report import render


BASE = Path(__file__).resolve().parent
ARCHIVE = WEEK08 / 'outputs' / 'mavic3'


def _read_csv(file):
    with file.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def _write_legs(archive, name, rows):
    with archive.open(name, 'w') as raw, TextIOWrapper(raw, encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def _sources(folder, manifest, routes):
    """用清单恢复源索引，逐份对照 KMZ。最小样件与批次分开统计。"""
    key = manifest['sample_source']
    if set(manifest['samples']) != {'minimal.kmz', 'camera.kmz'}:
        raise ValueError('第 8 周样件清单不完整')
    for name, sample in manifest['samples'].items():
        segment = closed_segment(routes[key], sample['first'], sample['last'])
        yield key, name, segment, (folder / name).read_bytes(), True
    parts = _read_csv(folder / 'segments.csv')
    if len(parts) != manifest['kmz']:
        raise ValueError('分段清单数量不匹配')
    ends = {}
    with ZipFile(folder / 'segments.zip') as source:
        if source.namelist() != [item['file'] for item in parts]:
            raise ValueError('分段清单与 KMZ 包目录不匹配')
        for item in parts:
            key, name = item['key'], item['file']
            start, end = int(item['first_index']), int(item['last_index'])
            if start != ends.get(key, 0) or not start < end < len(routes[key]):
                raise ValueError(f'{name} 源航段不连续')
            ends[key] = end
            data = source.read(name)
            if sha256(data).hexdigest() != item['sha256']:
                raise ValueError(f'{name} 校验值不匹配')
            segment = closed_segment(routes[key], start, end)
            p = segment.points[0]
            origin = tuple(float(item[f'simulated_home_{k}']) for k in ('lon', 'lat', 'altitude_m'))
            if origin != (p.lon, p.lat, p.ground) or int(item['waypoints']) != len(segment.points):
                raise ValueError(f'{name} 模拟起飞点或航点数量不匹配')
            yield key, name, segment, data, False
    if ends != {key: len(points) - 1 for key, points in routes.items()}:
        raise ValueError('批次缺少航段')


def _terrain(src, window):
    bounds = Window(window['col'], window['row'], window['cols'], window['rows'])
    return Terrain.read(src, bounds, nonpositive_missing=True)


def _avoid(player, segment, grid, model, rings, obstacles, manifest, actions):
    """只改变离线候选轨迹。原件、冲突和直返检查结果均单独保留。"""
    summary = player['summary']
    if summary['vertical_obstacle_ids']:
        return 'home_blocked'
    if not summary['obstacle_hits']:
        return 'not_needed'
    candidate = obstacles.detour(segment, grid, model, rings, manifest['max_height_m'], manifest['max_points'])
    if candidate is None:
        return 'no_candidate'
    stats, _, replay, _ = rehearse(candidate, grid, manifest['speed'], model, actions=actions,
                                    rings=rings, obstacles=obstacles)
    if (stats['below'] or stats['unknown'] or stats['zone_hits'] or stats['obstacle_hits'] or
            stats['vertical_obstacle_ids'] or stats['photos'] != summary['photos']):
        return 'no_candidate'
    replay['extra'] = [i for i, point in enumerate(candidate.points) if point.index == -1]
    replay['gap'] = round(obstacles.clearance(obstacles.coordinates(candidate.points)), 4)
    player['detour'] = replay
    return 'candidate'


def _demo(segment, grid, model, rings, manifest):
    data = json.loads((BASE / 'simulated_obstacles.geojson').read_text(encoding='utf-8'))
    field = Obstacles(data, grid)
    _, _, player, _ = rehearse(segment, grid, manifest['speed'], model, rings=rings, obstacles=field)
    status = _avoid(player, segment, grid, model, rings, field, manifest, True)
    player.update(area='minimal_02', name='模拟线缆', sample=True, demo=True, obstacles=field.drawings,
                  margin=field.margin, detour_status=status)
    return player


def prepare(folder, dest, rth_m, zones=None, obstacle_data=None, margin=3.):
    manifest = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    if (manifest['model'], manifest['wpml'], manifest['height_mode']) != ('mavic3', WPML, RELATIVE):
        raise ValueError('本预演只接受第 8 周普通版御 3 相对起飞点航线')
    if sha256(SOURCE.read_bytes()).hexdigest() != manifest['source_sha256']:
        raise ValueError('第 7 周航点与第 8 周归档不一致')
    geo = json.loads(SOURCE.with_name('metadata.json').read_text(encoding='utf-8'))
    with RASTER.open('rb') as stream:
        if file_digest(stream, 'sha256').hexdigest() != SHA256 or geo['raster_sha256'] != SHA256:
            raise ValueError('原始地表校验失败')
    model = Model(clearance_m=manifest['clearance_m'], rth_m=rth_m)
    settings = Settings(speed=manifest['speed'])
    inputs = read_routes(SOURCE)
    results = _read_csv(folder / 'routes.csv')
    routes = {r['key']: checked_points(inputs[r['key']], model.clearance_m)
              for r in results if r['status'] == 'verified'}
    blocked = [r['key'] for r in results if r['status'] != 'verified']
    windows = {f"matched_{w['area']}_98_capg": w for w in geo['windows']}
    earth = EarthPreview()
    missions, summaries, terrain_data, grids, rings = [], [], {}, {}, {}
    fields, demo = {}, None
    with rasterio.open(RASTER) as src, ZipFile(dest / 'legs.zip', 'w', ZIP_DEFLATED) as records:
        for key, name, segment, data, sample in _sources(folder, manifest, routes):
            # 先核对实际执行文件与源字段，避免把重新生成的任务误作归档回读。
            actions = name != 'minimal.kmz'
            verify_kmz(data, segment, settings, actions=actions)
            w = windows[key]
            area = w['area']
            if area not in grids:
                grid = _terrain(src, w)
                grids[area] = grid
                rings[area] = zone_rings(zones, grid)
                fields[area] = Obstacles(obstacle_data, grid, margin) if obstacle_data is not None else None
                first = grid.lonlat([[0, 0]])[0]
                terrain_data[area] = dict(z=grid.z.tolist(), width=w['width_m'], height=w['height_m'],
                                          lon=first[0], lat=first[1], dx=grid.transform.a, dy=grid.transform.e,
                                          zones=rings[area], obstacles=fields[area].drawings if fields[area] else [])
            field = fields[area]
            summary, rows, player, agl = rehearse(segment, grids[area], settings.speed, model,
                                                 actions=actions, rings=rings[area], obstacles=field)
            summary['detour_status'] = 'unchecked'
            if field:
                summary['detour_status'] = _avoid(player, segment, grids[area], model, rings[area],
                                                  field, manifest, actions)
            elif key == SAMPLE and name == 'camera.kmz':
                demo = _demo(segment, grids[area], model, rings[area], manifest)
            _write_legs(records, name.removesuffix('.kmz') + '.csv', rows)
            summaries.append(dict(file=name, area=area, sample=int(sample), sha256=sha256(data).hexdigest(), **summary))
            player.update(area=area, name=Path(name).name, sample=sample)
            missions.append(player)
            earth.add('样件' if sample else area, Path(name).name, segment, summary, agl, sample=sample)
            if len(missions) % 200 == 0:
                print(len(missions), 'KMZ checked', flush=True)
    batch = [row for row in summaries if not row['sample']]
    if (sum(row['photos'] for row in batch) != manifest['photos'] or
            sum(row['points'] for row in batch) != manifest['waypoints']):
        raise ValueError('航点或曝光总数不一致')
    earth.save(dest / 'earth_preview.kmz')
    with (dest / 'missions.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summaries[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(summaries)
    return dict(model=asdict(model), speed=settings.speed, blocked=blocked, terrain=terrain_data,
                missions=missions, demo=demo, obstacleMargin=margin if obstacle_data else None,
                simulated=bool(obstacle_data and obstacle_data.get('simulated'))), summaries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', default=ARCHIVE, type=Path)
    parser.add_argument('--rth', default=120., type=float, help='直线返航情景设定高度，米')
    parser.add_argument('--zones', type=Path, help='现场提供的 WGS84 禁飞区 GeoJSON')
    parser.add_argument('--obstacles', type=Path, help='三维 WGS84 点状障碍物及折线线缆 GeoJSON')
    parser.add_argument('--obstacle-margin', default=3., type=float, help='障碍物表面额外缓冲距离，米')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    zones = json.loads(args.zones.read_text(encoding='utf-8-sig')) if args.zones else None
    obstacles = json.loads(args.obstacles.read_text(encoding='utf-8-sig')) if args.obstacles else None
    if args.obstacles and not isinstance(obstacles, dict):
        parser.error('障碍物图层需要 GeoJSON FeatureCollection')
    args.output = args.output or BASE / ('obstacle_outputs' if args.obstacles else 'outputs')
    args.output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output) as tmp:
        dest = Path(tmp)
        payload, summaries = prepare(args.archive, dest, args.rth, zones, obstacles, args.obstacle_margin)
        render(payload, summaries, dest, args.zones)
        for path in dest.iterdir():
            path.replace(args.output / path.name)
    print(f'{len(summaries)} missions including samples in {args.output}')


if __name__ == '__main__':
    main()
