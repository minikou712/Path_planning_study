"""路径规划统一结果类型与栅格/坐标校验工具。"""

from collections.abc import Sequence
from dataclasses import dataclass
import math
from typing import Any

from week02.smoothing.smooth_path import ClearanceReport


Point2D = tuple[float, float]
Point3D = tuple[float, float, float]
Grid2D = tuple[str, ...]
Grid3D = tuple[tuple[str, ...], ...]


@dataclass(frozen=True)
class PlanResult:
    """所有二维与三维路径规划函数的统一返回结构。"""

    method: str
    dimension: int
    path: tuple[tuple[float, ...], ...] | None
    length_m: float | None
    climb_m: float | None
    elapsed_ms: float
    expanded_count: int
    resolution_m: float = 1.0
    raw: Any = None

    @property
    def success(self) -> bool:
        """是否成功找到可行路径。"""
        return self.path is not None


@dataclass(frozen=True)
class SmoothResult:
    """路径平滑函数的统一返回结构。"""

    method: str
    curve: tuple[Point2D, ...]
    length_m: float
    clearance: ClearanceReport | None = None
    subdivisions: int = 0
    resolution_m: float = 1.0


def validate_resolution(resolution_m: float) -> float:
    """校验分辨率必须为有限正数。"""
    if isinstance(resolution_m, bool):
        raise ValueError(f"resolution_m must be a positive number, got {resolution_m!r}")
    value = float(resolution_m)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"resolution_m must be finite and > 0, got {resolution_m!r}")
    return value


def validate_non_negative(value: float, name: str) -> float:
    """校验裕度等参数必须为有限非负数。"""
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a non-negative number, got {value!r}")
    num = float(value)
    if not math.isfinite(num) or num < 0.0:
        raise ValueError(f"{name} must be finite and >= 0, got {value!r}")
    return num


def normalize_grid_2d(grid: Sequence[str]) -> Grid2D:
    """将二维字符串地图规范化为不可变矩形 tuple[str, ...]。"""
    if isinstance(grid, (str, bytes)):
        raise ValueError("grid must be a sequence of row strings, not a single string")
    rows = tuple(grid)
    if not rows:
        raise ValueError("2D grid must be non-empty")
    if any(not isinstance(row, str) for row in rows):
        raise ValueError("2D grid rows must all be strings")
    width = len(rows[0])
    if width == 0:
        raise ValueError("2D grid must be non-empty")
    if any(len(row) != width for row in rows):
        raise ValueError("2D grid rows must all be equal-length strings")
    return rows


def normalize_grid_3d(grid: Sequence[Sequence[str]]) -> Grid3D:
    """将三维体素地图规范化为不可变长方体 tuple[tuple[str, ...], ...]。"""
    if isinstance(grid, (str, bytes)):
        raise ValueError("3D grid must be a sequence of 2D layers")
    layers = tuple(normalize_grid_2d(layer) for layer in grid)
    if not layers:
        raise ValueError("3D grid must be non-empty")
    height = len(layers[0])
    width = len(layers[0][0])
    if any(len(layer) != height or len(layer[0]) != width for layer in layers):
        raise ValueError("All 3D grid layers must share the same (rows, cols) shape")
    return layers


def as_grid_coord_2d(point: Sequence[int | float], name: str = "point") -> tuple[int, int]:
    """校验并返回二维离散栅格坐标 (row, col)。"""
    if len(point) != 2:
        raise ValueError(f"{name} must have length 2, got {point!r}")
    r, c = point[0], point[1]
    if isinstance(r, bool) or isinstance(c, bool) or not (isinstance(r, int) and isinstance(c, int)):
        raise ValueError(f"{name} must be integer grid coordinates (row, col), got {point!r}")
    return (r, c)


def as_grid_coord_3d(point: Sequence[int | float], name: str = "point") -> tuple[int, int, int]:
    """校验并返回三维离散体素坐标 (x, y, z)。"""
    if len(point) != 3:
        raise ValueError(f"{name} must have length 3, got {point!r}")
    x, y, z = point[0], point[1], point[2]
    if (
        isinstance(x, bool)
        or isinstance(y, bool)
        or isinstance(z, bool)
        or not (isinstance(x, int) and isinstance(y, int) and isinstance(z, int))
    ):
        raise ValueError(f"{name} must be integer voxel coordinates (x, y, z), got {point!r}")
    return (x, y, z)


def as_float_point_2d(point: Sequence[int | float], name: str = "point") -> Point2D:
    if isinstance(point, (str, bytes)) or len(point) != 2:
        raise ValueError(f"{name} must be a 2-element numeric sequence, got {point!r}")
    r, c = point[0], point[1]
    if isinstance(r, bool) or isinstance(c, bool):
        raise ValueError(f"{name} coordinates must be finite numbers, got {point!r}")
    rf, cf = float(r), float(c)
    if not (math.isfinite(rf) and math.isfinite(cf)):
        raise ValueError(f"{name} coordinates must be finite numbers, got {point!r}")
    return (rf, cf)


def as_float_point_3d(point: Sequence[int | float], name: str = "point") -> Point3D:
    if isinstance(point, (str, bytes)) or len(point) != 3:
        raise ValueError(f"{name} must be a 3-element numeric sequence, got {point!r}")
    x, y, z = point[0], point[1], point[2]
    if isinstance(x, bool) or isinstance(y, bool) or isinstance(z, bool):
        raise ValueError(f"{name} coordinates must be finite numbers, got {point!r}")
    xf, yf, zf = float(x), float(y), float(z)
    if not (math.isfinite(xf) and math.isfinite(yf) and math.isfinite(zf)):
        raise ValueError(f"{name} coordinates must be finite numbers, got {point!r}")
    return (xf, yf, zf)
