"""第 7 周批量复核黄山归档，或读取独立 WGS84 巡检 CSV。"""

import argparse
import csv
from hashlib import file_digest, sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import pyproj
import rasterio
from rasterio.windows import Window

from week06_5.terrain import OUTPUT as ARCHIVE, RASTER, SHA256, TRACKS
from week07.mission import Mission, analyse, read_inspection
from week07.terrain import Terrain


OUTPUT = Path(__file__).parent / 'outputs'
ISSUE_FIELDS = ['key', 'start', 'end', 'returning', 'status', 'reason', 'min_known_m', 't']


def _write_rows(path, rows, fields=None):
    with path.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields or list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def _metadata(src, args, huangshan):
    return dict(raster=args.raster.name, crs=src.crs.to_string() if src.crs else None,
                resolution=src.res, affine=list(src.transform)[:6], shape=src.shape,
                nodata=str(src.nodata) if src.nodata is not None else None,
                nonpositive_missing=huangshan, unit='m', scale=src.scales[0], offset=src.offsets[0],
                height_reference=args.height_reference or 'same as raster, vertical datum unconfirmed',
                height_accuracy='unknown', coordinates='WGS84 longitude,latitude',
                clearance_m=args.clearance, yaw='clockwise from true north [-180,180)',
                pitch='degrees from horizontal, nadir -90', rasterio=rasterio.__version__,
                pyproj=pyproj.__version__)


def _archive_mission(item, terrain, record, tracks):
    """旧 X、Y 是窗口首末样本中心间的东、南向坐标，先还原原始像素位置。"""
    key = record['key']
    path = tracks[key]
    span = [item['width_m'], item['height_m']]
    pixels = path[:, :2] / span * [terrain.cols - 1, terrain.rows - 1]
    shots = tracks[key + '_shots'] if record['suite'] == 'matched' else None
    return Mission(key, pixels, path[:, 2], list(range(len(path))), shots)


def _archive(src, metadata, dest):
    manifest = json.loads((ARCHIVE / 'areas.json').read_text(encoding='utf-8'))
    if (src.crs.to_string() != manifest['crs'] or list(src.shape) != manifest['shape'] or
            list(src.transform)[:6] != manifest['transform'] or manifest['sha256'] != SHA256):
        raise ValueError('高程栅格与第 6.5 周地块清单不匹配')
    metadata.update(repository=manifest['repository'], revision=manifest['revision'],
                    raster_sha256=SHA256, tracks_sha256=sha256(TRACKS.read_bytes()).hexdigest(),
                    detail='matched CAPG 98%', windows=manifest['areas'])
    summaries, problems = [], []
    with np.load(TRACKS, allow_pickle=False) as tracks, (dest / 'waypoints.csv').open(
            'w', encoding='utf-8-sig', newline='') as stream:
        if str(tracks['revision']) != manifest['revision']:
            raise ValueError('航迹与地块版本不一致')
        records = json.loads(str(tracks['records']))
        writer = None
        for item in manifest['areas']:
            window = Window(item['col'], item['row'], item['cols'], item['rows'])
            terrain = Terrain.read(src, window, nonpositive_missing=True)
            if np.count_nonzero(~np.isfinite(terrain.z)) != item['missing_count']:
                raise ValueError('缺测像元计数不一致')
            selected = [r for r in records if r['area'] == item['area']]
            detail_key = f"matched_{item['area']}_98_capg"
            if not any(r['key'] == detail_key for r in selected):
                raise ValueError(f'缺少 {detail_key}')
            for record in selected:
                mission = _archive_mission(item, terrain, record, tracks)
                summary, rows, issues = analyse(terrain, mission, metadata['clearance_m'],
                                                details=mission.name == detail_key)
                summaries.append(dict(area=item['area'], band=item['band'], **summary))
                problems.extend(issues)
                if rows:
                    if writer is None:
                        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
                        writer.writeheader()
                    writer.writerows(rows)
                    print(item['area'], summary['status'], 'known min', round(summary['min_known_m'], 3),
                          'missing segments', summary['missing'], 'return', summary['return_status'], flush=True)
        if len(summaries) != len(records) or len({s['key'] for s in summaries}) != len(records):
            raise ValueError('归档存在重复或未匹配的航迹')
    return summaries, problems


def _inspection(src, metadata, args, dest):
    terrain = Terrain.read(src, nonpositive_missing=metadata['nonpositive_missing'])
    mission = read_inspection(args.csv, terrain, default_agl=args.default_agl)
    summary, rows, problems = analyse(terrain, mission, args.clearance)
    with args.csv.open(encoding='utf-8-sig', newline='') as stream:
        sources = sorted({r['source'] for r in csv.DictReader(stream)})
    metadata.update(csv=args.csv.name, csv_sha256=sha256(args.csv.read_bytes()).hexdigest(),
                    sources=sources, default_agl_m=args.default_agl)
    _write_rows(dest / 'waypoints.csv', rows)
    print(mission.name, summary['status'], 'return', summary['return_status'])
    return [summary], problems


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv', type=Path, help='WGS84 顺序巡检点，首行为起点，默认使用黄山全部归档')
    parser.add_argument('--raster', type=Path, default=RASTER, help='带 CRS 的米制高程 GeoTIFF')
    parser.add_argument('--clearance', type=float, default=25., help='最低净空，米')
    parser.add_argument('--default-agl', type=float, default=50., help='CSV 空白高度使用的离地高度，米')
    parser.add_argument('--height-reference', help='航点、目标与地表共同的垂直基准，用于记录')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    output = args.output or OUTPUT
    if args.csv and not args.output:
        example = Path(__file__).with_name('inspection.csv')
        output = OUTPUT / ('inspection' if args.csv.resolve() == example else 'custom')
    if not args.raster.is_file():
        parser.error('未找到 GeoTIFF，请按 README 第 9 节取得作者数据或传入 --raster')
    with args.raster.open('rb') as stream:
        raster_hash = file_digest(stream, 'sha256').hexdigest()
    huangshan = raster_hash == SHA256
    if not huangshan and (args.csv is None or args.raster.resolve() == RASTER.resolve()):
        parser.error('第 6.5 周源 GeoTIFF 校验失败')
    output.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=output) as tmp, rasterio.open(args.raster) as src:
        dest = Path(tmp)
        metadata = _metadata(src, args, huangshan)
        metadata['raster_sha256'] = raster_hash
        if args.csv:
            summaries, problems = _inspection(src, metadata, args, dest)
        else:
            summaries, problems = _archive(src, metadata, dest)
        _write_rows(dest / 'routes.csv', summaries)
        _write_rows(dest / 'issues.csv', problems, ISSUE_FIELDS)
        (dest / 'metadata.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2,
                                                       allow_nan=False) + '\n', encoding='utf-8')
        for file in dest.iterdir():
            file.replace(output / file.name)
    print(f'Saved {output} | {len(summaries)} routes | {len(problems)} flagged segments')


if __name__ == '__main__':
    main()
