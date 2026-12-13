"""二维轨迹平滑与连续曲线净空检测统一函数接口（封装 week02/smoothing）。"""

from collections.abc import Sequence

from week02.benchmark_map import path_length as _path_length_2d
from week02.smoothing.smooth_path import (
    ClearanceReport,
    check_curve_clearance as _check_curve_clearance,
    clamped_cubic_bspline as _clamped_cubic_bspline,
    natural_cubic_spline as _natural_cubic_spline,
    safe_clamped_bspline as _safe_clamped_bspline,
    simplify_collinear as _simplify_collinear,
)

from planners.types import (
    Point2D,
    SmoothResult,
    as_float_point_2d,
    normalize_grid_2d,
    validate_non_negative,
    validate_resolution,
)


SMOOTH_METHODS: tuple[str, ...] = ("natural_cubic", "bspline", "safe_bspline")


def simplify_path(waypoints: Sequence[Sequence[int | float]], eps: float = 1e-9) -> tuple[Point2D, ...]:
    """去除折线直段上多余的共线中间点和连续重复点。"""
    pts = [as_float_point_2d(p, "waypoint") for p in waypoints]
    return tuple(_simplify_collinear(pts, eps=eps))


def check_clearance_2d(
    curve: Sequence[Sequence[int | float]],
    grid: Sequence[str],
    *,
    resolution_m: float = 1.0,
    safety_margin: float = 0.25,
) -> ClearanceReport:
    """对连续二维曲线逐点并逐微弦检测净空与碰撞。"""
    norm_grid = normalize_grid_2d(grid)
    res_m = validate_resolution(resolution_m)
    margin_m = validate_non_negative(safety_margin, "safety_margin")
    pts = [as_float_point_2d(p, "curve point") for p in curve]
    return _check_curve_clearance(
        pts, norm_grid, resolution=res_m, safety_margin=margin_m
    )


def smooth_path(
    waypoints: Sequence[Sequence[int | float]],
    *,
    grid: Sequence[str] | None = None,
    method: str = "safe_bspline",
    safety_margin: float = 0.25,
    resolution_m: float = 1.0,
    simplify: bool = True,
    samples_per_segment: int = 20,
    num_samples: int = 240,
    max_subdivisions: int = 4,
) -> SmoothResult:
    """统一二维路径平滑入口，支持 natural_cubic / bspline / safe_bspline。"""
    res_m = validate_resolution(resolution_m)
    margin_m = validate_non_negative(safety_margin, "safety_margin")
    if isinstance(max_subdivisions, bool) or max_subdivisions < 0:
        raise ValueError(f"max_subdivisions must be >= 0, got {max_subdivisions!r}")
    if isinstance(samples_per_segment, bool) or samples_per_segment < 1:
        raise ValueError(f"samples_per_segment must be >= 1, got {samples_per_segment!r}")
    if isinstance(num_samples, bool) or num_samples < 2:
        raise ValueError(f"num_samples must be >= 2, got {num_samples!r}")

    key = method.strip().lower()
    if key not in SMOOTH_METHODS:
        raise ValueError(f"Unknown smoothing method {method!r}; choose from {SMOOTH_METHODS}")

    norm_grid = normalize_grid_2d(grid) if grid is not None else None
    pts = [as_float_point_2d(p, "waypoint") for p in waypoints]
    if simplify:
        pts = _simplify_collinear(pts)

    subdivisions = 0
    report: ClearanceReport | None = None

    if key == "natural_cubic":
        curve = _natural_cubic_spline(pts, samples_per_segment=samples_per_segment)
        if norm_grid is not None:
            report = _check_curve_clearance(
                curve, norm_grid, resolution=res_m, safety_margin=margin_m
            )
    elif key == "bspline":
        curve = _clamped_cubic_bspline(pts, num_samples=num_samples)
        if norm_grid is not None:
            report = _check_curve_clearance(
                curve, norm_grid, resolution=res_m, safety_margin=margin_m
            )
    else:
        if norm_grid is None:
            raise ValueError("grid is required when method='safe_bspline'")
        curve, report, subdivisions = _safe_clamped_bspline(
            pts,
            norm_grid,
            safety_margin=margin_m,
            resolution=res_m,
            max_subdivisions=max_subdivisions,
            num_samples=num_samples,
        )

    curve_tuple = tuple(curve)
    length_m = report.curve_length_m if report is not None else _path_length_2d(curve_tuple, resolution=res_m)
    return SmoothResult(
        method=key,
        curve=curve_tuple,
        length_m=length_m,
        clearance=report,
        subdivisions=subdivisions,
        resolution_m=res_m,
    )
