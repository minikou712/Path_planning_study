"""按作者公开的 process_dem 和 extract_task_areas 复建黄山地块。"""

import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.interpolate import RectBivariateSpline


BASE = Path(__file__).resolve().parent
SOURCE = BASE / '.cache' / 'source'
RASTER = SOURCE / 'Data' / 'AW3D30huangshan.tif'
AREAS = BASE / '.cache' / 'areas'
OUTPUT = BASE / 'outputs'
TRACKS = OUTPUT / 'tracks.npz'
METRICS = OUTPUT / 'metrics.csv'
REPOSITORY = 'https://github.com/goyasq/UAV-CAPG-Mountainous-Coverage'
REVISION = 'f4b6e84bd1677f87391ef61bd3f4a710a2a7e30c'
SHA256 = 'a9f0692cc846d64a1c7e3d8d666c694b0abd852673697ec517dbcad78126182a'
BANDS = {'high': (200, 300, .08), 'medium': (100, 200, .04),
         'low': (30, 100, .02), 'minimal': (10, 30, .01)}


def check_source():
    head = subprocess.check_output(['git', '-C', SOURCE, 'rev-parse', 'HEAD'], text=True).strip()
    if head != REVISION or hashlib.sha256(RASTER.read_bytes()).hexdigest() != SHA256:
        raise ValueError('请核对作者仓库版本和 AW3D30huangshan.tif 校验值')
    subprocess.run(['git', '-C', SOURCE, 'diff', '--quiet', 'HEAD', '--', '*.py'], check=True)


def pixel_axes(transform, shape):
    """沿左上角参考纬度做球面距离换算，复用原脚本的像元间距和行序。"""
    rows, cols = shape
    lat = np.radians(transform.f)
    dlon = np.radians(transform.c + np.arange(cols) * transform.a) - np.radians(transform.c)
    dlat = np.radians(transform.f + np.arange(rows) * transform.e) - lat
    radius = 6371000.0
    x = 2 * radius * np.arcsin(np.abs(np.cos(lat) * np.sin(dlon / 2)))
    y = 2 * radius * np.arcsin(np.abs(np.sin(dlat / 2)))
    return x, y


def select_windows(dem, rows, cols):
    """按原始窗口 σ 降序取样，所有档位共用 100 像素的中心间隔。"""
    valid = dem > 0
    terrain = np.where(valid, dem, np.mean(dem[valid]))
    dy, dx = np.gradient(terrain)
    gradient = np.hypot(dx, dy)
    del dx, dy
    gradient[~valid] = np.nan
    terrain[~valid] = np.nan
    candidates = {key: [] for key in BANDS}
    for r in range(0, dem.shape[0] - rows + 1, rows // 4):
        for c in range(0, dem.shape[1] - cols + 1, cols // 4):
            if not valid[r + rows // 2, c + cols // 2]:
                continue
            region = np.s_[r:r+rows, c:c+cols]
            if valid[region].mean() < .75:
                continue
            sigma = np.nanstd(terrain[region])
            slope = np.nanmean(gradient[region])
            for key, (low, high, minimum) in BANDS.items():
                if low <= sigma <= high and slope >= minimum:
                    candidates[key].append((r, c, float(sigma)))
                    break
    chosen = []
    for key, windows in candidates.items():
        count = 0
        for r, c, sigma in sorted(windows, key=lambda w: w[2], reverse=True):
            if any((r - i)**2 + (c - j)**2 < 100**2 for _, i, j, _ in chosen):
                continue
            chosen.append((key, r, c, sigma))
            count += 1
            if count == 5:
                break
        if count != 5:
            raise ValueError(f'{key} 只有 {count} 个合格窗口')
    return chosen


def prepare():
    import rasterio

    check_source()
    with rasterio.open(RASTER) as src:
        if src.crs.to_epsg() != 4326 or src.count != 1:
            raise ValueError('需要 WGS84 单波段高程')
        dem = src.read(1)
        transform = src.transform
    x, y = pixel_axes(transform, dem.shape)
    rows, cols = int(1000 / y[1]), int(1000 / x[1])
    AREAS.mkdir(parents=True, exist_ok=True)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    areas = []
    for band, row, col, sigma in select_windows(dem, rows, cols):
        name = f'{band}_{len(areas) % 5 + 1:02d}'
        raw = dem[row:row + rows, col:col + cols].astype(float)
        missing = raw <= 0
        raw[missing] = raw[~missing].mean()
        interp = RectBivariateSpline(np.arange(rows), np.arange(cols), raw, kx=1, ky=1)
        surface = interp(np.linspace(0, rows - 1, rows * 5), np.linspace(0, cols - 1, cols * 5))
        width = x[col + cols - 1] - x[col]
        height = y[row + rows - 1] - y[row]
        xx, yy = np.meshgrid(np.linspace(0, width, cols * 5), np.linspace(0, height, rows * 5))
        for suffix, grid in [('dem', surface), ('x_meters', xx), ('y_meters', yy)]:
            np.save(AREAS / f'{name}_{suffix}.npy', grid)
        west, north = transform * (col, row)
        east, south = transform * (col + cols, row + rows)
        areas.append(dict(area=name, band=band, sigma_m=sigma, row=row, col=col, rows=rows, cols=cols,
                          bounds_wgs84=[west, south, east, north], width_m=width, height_m=height,
                          missing_count=int(missing.sum()), interpolated_std_m=float(surface.std()),
                          z_min_m=float(raw.min()), z_max_m=float(raw.max())))
        print(name, row, col, round(sigma, 3), 'missing', missing.sum())
    metadata = dict(repository=REPOSITORY, revision=REVISION, raster=RASTER.name, sha256=SHA256,
                    crs='EPSG:4326', transform=list(transform)[:6], shape=dem.shape,
                    pixel_size_m=[x[1], y[1]], local_axes='east, south', upscale=5, areas=areas)
    (OUTPUT / 'areas.json').write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    prepare()
