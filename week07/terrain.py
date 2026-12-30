"""在原始 GeoTIFF 像元中心之间插值。航段按栅格坐标和高程线性插值。"""

from dataclasses import dataclass
from math import ceil, floor, isfinite

import numpy as np
from pyproj import Transformer

from week07.navigation import transform_points


@dataclass(frozen=True)
class Clearance:
    """minimum_m 和 t 仅描述有数据的部分。缺测时不能据此判为通过。"""

    minimum_m: float | None
    t: float | None
    missing: str = ''

    def status(self, required_m):
        if self.minimum_m is not None and self.minimum_m < required_m:
            return 'below'
        if self.missing:
            return 'unknown'
        return 'pass'


def _snap(x):
    # 只消除仿射正逆变换在整数格网上的舍入误差。
    nearest = round(x)
    return nearest if abs(x - nearest) < 1e-8 else x


def _crossings(start, end, size):
    if start == end:
        return []
    low, high = sorted((start, end))
    return [(k - start) / (end - start)
            for k in range(max(0, floor(low) + 1), min(size, ceil(high)))]


class Terrain:
    """栅格的局部坐标为 (列, 行)，首个像元中心为 (0, 0)。高度单位为米。"""

    def __init__(self, elevations, transform, crs):
        self.z = np.asarray(elevations, dtype=float)
        self.rows, self.cols = self.z.shape
        if min(self.rows, self.cols) < 2 or not crs:
            raise ValueError('高程窗口至少 2×2，且须有坐标系')
        self.transform = transform
        self.crs = crs
        self.to_wgs = Transformer.from_crs(crs, 4326, always_xy=True)
        self.from_wgs = Transformer.from_crs(4326, crs, always_xy=True)

    @classmethod
    def read(cls, src, window=None, *, nonpositive_missing=False):
        if src.crs is None:
            raise ValueError('GeoTIFF 缺少 CRS')
        unit = (src.units[0] or 'm').lower()
        if unit not in ('m', 'metre', 'meter', 'metres', 'meters'):
            raise ValueError('高程波段须为米')
        band = src.read(1, window=window, masked=True, out_dtype='float64')
        z = band.filled(np.nan) * src.scales[0] + src.offsets[0]
        if nonpositive_missing:
            # 只对黄山源图启用上游缺测规则，普通 DEM 可包含零或负高程。
            z[z <= 0] = np.nan
        transform = src.transform if window is None else src.window_transform(window)
        return cls(z, transform, src.crs)

    def lonlat(self, pixels):
        col, row = np.asarray(pixels, dtype=float).reshape(-1, 2).T
        x, y = self.transform @ (col + .5, row + .5)
        return transform_points(self.to_wgs, np.column_stack((x, y)))

    def pixels(self, lonlat):
        x, y = transform_points(self.from_wgs, lonlat).T
        col, row = (~self.transform) @ (x, y)
        return np.column_stack((col, row)) - .5

    def _inside(self, x, y):
        return 0 <= x <= self.cols - 1 and 0 <= y <= self.rows - 1

    def elevation(self, x, y):
        """只要求权重非零的像元有效，正落在边界时无须借用旁边的缺测值。"""
        x, y = _snap(x), _snap(y)
        if not self._inside(x, y):
            return None
        left, top = floor(x), floor(y)
        dx, dy = x - left, y - top
        z = self.z
        value = (1 - dx) * (1 - dy) * z[top, left]
        if dx:
            value += dx * (1 - dy) * z[top, left + 1]
        if dy:
            value += (1 - dx) * dy * z[top + 1, left]
        if dx and dy:
            value += dx * dy * z[top + 1, left + 1]
        return float(value) if isfinite(value) else None

    def segment(self, start, end):
        """逐格求净空的解析最小值，包含格线交点、端点和二次函数的内部极小点。"""
        x0, y0, h0 = map(float, start)
        x1, y1, h1 = map(float, end)
        if not all(map(isfinite, (x0, y0, x1, y1))):
            raise ValueError('航段平面坐标须有限')
        x0, y0, x1, y1 = map(_snap, (x0, y0, x1, y1))
        if not isfinite(h0) or not isfinite(h1):
            reasons = {'missing_altitude'}
            for x, y in ((x0, y0), (x1, y1)):
                if self.elevation(x, y) is None:
                    reasons.add('nodata' if self._inside(x, y) else 'outside')
            return Clearance(None, None, '+'.join(sorted(reasons)))
        dx, dy, dh = x1 - x0, y1 - y0, h1 - h0
        knots = {0., 1., *_crossings(x0, x1, self.cols), *_crossings(y0, y1, self.rows)}
        best = float('inf')
        critical = None
        gaps = set()

        def at(t):
            nonlocal best, critical
            x, y = x0 + dx * t, y0 + dy * t
            z = self.elevation(x, y)
            if z is None:
                gaps.add('nodata' if self._inside(_snap(x), _snap(y)) else 'outside')
                return None
            clearance = h0 + t * dh - z
            if clearance < best:
                best, critical = clearance, t
            return clearance

        a, left = 0., at(0.)
        for b in sorted(knots)[1:]:
            middle = at((a + b) / 2)
            right = at(b)
            if left is not None and middle is not None and right is not None:
                # 区间归一化至 u∈[0,1] 后，f(u)=A u² + B u + f(0)。
                quadratic = 2 * (left + right - 2 * middle)
                linear = right - left - quadratic
                if quadratic > 0 and -2 * quadratic < linear < 0:
                    at(a + (b - a) * (-linear / (2 * quadratic)))
            a, left = b, right
        return Clearance(best if critical is not None else None, critical, '+'.join(sorted(gaps)))
