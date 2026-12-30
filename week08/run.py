"""从第 7 周的 waypoints.csv 批量生成、回读 DJI 航线，或检查现有 KMZ。"""

import argparse
import csv
from dataclasses import asdict
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path
from tempfile import TemporaryDirectory
from time import time_ns
from zipfile import ZipFile

from week08.missions import checked_points, closed_segment, read_routes, split_route
from week08.verify import inspect_kmz, verify_kmz
from week08.wpml import MODELS, RELATIVE, WPML, Settings, build_kmz


BASE = Path(__file__).resolve().parent
SOURCE = BASE.parent / 'week07' / 'outputs' / 'waypoints.csv'
SAMPLE = 'matched_minimal_02_98_capg'


def _write_csv(path, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def _samples(dest, points, segments, settings, timestamp):
    # 使用同一段最初的几个点。先验证无动作最小闭环，再加入姿态与曝光。
    samples = {}
    for name, end, actions in [('minimal.kmz', 1, False), ('camera.kmz', 3, True)]:
        last = min(end, segments[0].last, (len(segments[0].points)-1)//2)
        segment = closed_segment(points, 0, last)
        data = build_kmz(segment, settings, timestamp, actions=actions)
        (dest / name).write_bytes(data)
        verify_kmz((dest / name).read_bytes(), segment, settings, actions=actions)
        samples[name] = dict(first=0, last=last, count=len(segment.points),
                             photos=sum(p.photo for p in segment.points) if actions else 0)
    return samples


def _save_route(archive, key, points, segments, settings, timestamp):
    rows = []
    for number, segment in enumerate(segments, start=1):
        filename = f'{key}/part_{number:03d}.kmz'
        data = build_kmz(segment, settings, timestamp)
        verify_kmz(data, segment, settings)
        archive.writestr(filename, data)
        start = segment.points[0]
        heights = segment.heights
        rows.append(dict(file=filename, key=key, part=number, first_index=segment.first,
                         last_index=segment.last, retrace=int(segment.retrace),
                         simulated_home_lon=start.lon, simulated_home_lat=start.lat,
                         simulated_home_altitude_m=start.ground,
                         min_relative_m=min(heights), max_relative_m=max(heights),
                         waypoints=len(segment.points), photos=sum(p.photo for p in segment.points),
                         sha256=sha256(data).hexdigest()))
    if sum(row['photos'] for row in rows) != sum(p.photo for p in points):
        raise ValueError(f'{key} 曝光总数不一致')
    return rows


def export(args, settings, dest):
    source = args.waypoints
    routes = read_routes(source, args.key)
    timestamp = time_ns() // 1_000_000
    metadata = dict(source=source.name, source_sha256=sha256(source.read_bytes()).hexdigest(),
                    timestamp_ms=timestamp, wpml=WPML, **asdict(settings),
                    app='DJI Pilot 2' if settings.pilot else 'DJI Fly',
                    height_mode=RELATIVE, clearance_m=args.clearance, max_points=args.max_points,
                    min_height_m=args.min_height, max_height_m=args.max_height,
                    simulated_home='surface_m at first_index of each part',
                    return_path='reverse source legs, no extra photos, preserve source yaw and pitch',
                    device_verified=False, sample_source=None)
    summaries, parts = [], []
    with ZipFile(dest / 'segments.zip', 'w') as archive:
        for key, rows in routes.items():
            if key in ('.', '..') or any(char in key for char in '/\\:\x00'):
                raise ValueError(f'航迹名称含非法路径字符 {key!r}')
            result = dict(key=key, source_points=len(rows), status='blocked', reason='',
                          parts=0, exported_points=0, photos=0)
            summaries.append(result)
            try:
                points = checked_points(rows, args.clearance)
                segments = split_route(points, args.max_points, args.min_height, args.max_height)
            except ValueError as error:
                result['reason'] = str(error)
                print(key, 'blocked:', error, flush=True)
                continue
            if not metadata['sample_source'] or key == SAMPLE:
                metadata['samples'] = _samples(dest, points, segments, settings, timestamp)
                metadata['sample_source'] = key
            exported = _save_route(archive, key, points, segments, settings, timestamp)
            parts.extend(exported)
            result.update(parts=len(exported), status='verified',
                          exported_points=sum(row['waypoints'] for row in exported),
                          photos=sum(row['photos'] for row in exported))
            print(key, 'verified', len(exported), 'KMZ', result['photos'], 'photos', flush=True)
    _write_csv(dest / 'routes.csv', summaries)
    if not parts:
        raise ValueError('没有满足条件的完整航迹，未生成 KMZ')
    _write_csv(dest / 'segments.csv', parts)
    with ZipFile(dest / 'segments.zip') as archive:
        if archive.namelist() != [p['file'] for p in parts] or archive.testzip() is not None:
            raise ValueError('外层压缩包目录或 CRC 异常')
    if not settings.pilot:
        metadata['rth_height'] = None  # DJI Fly 由设备侧设置自动返航高度。
    metadata.update(routes=len(routes), blocked=sum(row['status'] == 'blocked' for row in summaries),
                    kmz=len(parts), photos=sum(row['photos'] for row in parts),
                    waypoints=sum(row['waypoints'] for row in parts))
    (dest / 'manifest.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2,
                                                  allow_nan=False) + '\n', encoding='utf-8')
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inspect', type=Path, help='只读查看 KMZ 的机型、模式、航点及动作数量')
    parser.add_argument('--waypoints', type=Path, default=SOURCE)
    parser.add_argument('--key', help='仅导出一个第 7 周航迹 key')
    parser.add_argument('--model', choices=MODELS, default='mavic3')
    parser.add_argument('--speed', type=float, default=3., help='仿真速度 m/s')
    parser.add_argument('--ellipsoid-offset', type=float, help='行业版所需的局部椭球高减栅格高程，米')
    parser.add_argument('--rth-height', type=float, default=120., help='Pilot 2 返航高度，米')
    parser.add_argument('--max-points', type=int, default=99, help='每个分段含返程的点数预算')
    parser.add_argument('--min-height', type=float, default=2., help='模拟相对起飞点最低高度，米')
    parser.add_argument('--max-height', type=float, default=120., help='模拟相对起飞点最高高度，米')
    parser.add_argument('--clearance', type=float, default=25., help='第 7 周净空复核阈值，米')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.inspect:
        print(json.dumps(inspect_kmz(args.inspect), ensure_ascii=False, indent=2))
        return
    if not isfinite(args.clearance) or args.clearance < 0:
        parser.error('净空阈值须为非负有限数')
    custom = args.waypoints.resolve() != SOURCE or args.key is not None
    output = args.output or BASE / 'outputs' / (f'custom_{args.model}' if custom else args.model)
    try:
        settings = Settings(args.model, args.speed, args.ellipsoid_offset, args.rth_height)
        output.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=output) as tmp:
            dest = Path(tmp)
            result = export(args, settings, dest)
            for file in sorted(dest.iterdir(), key=lambda p: p.name == 'manifest.json'):
                file.replace(output / file.name)
    except ValueError as error:
        parser.error(str(error))
    print(f"Saved {output} | {result['kmz']} KMZ | {result['blocked']} blocked")


if __name__ == '__main__':
    main()
