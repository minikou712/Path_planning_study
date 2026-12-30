"""论文融合实验使用的山地无人机统一能耗模型。

核心参数对应 CAPG 的四分量功率模型，并补入 Di Franco & Buttazzo
中用于转弯代价和电池安全阈值的工程约束。模块只依赖 Python 标准库，
因此可在没有 Plotly 或 OR-Tools 的环境中构造能耗报告和代价矩阵。
所有距离使用米，速度使用米/秒，功率使用瓦，能量使用瓦时。
"""

from collections.abc import Sequence
from dataclasses import dataclass, replace
from math import atan2, degrees, hypot, isfinite, sqrt


Point3D = tuple[float, float, float]


def _finite(name: str, value: float, *, minimum: float | None = None,
            strict: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite real number, got {value!r}")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{name} must be finite, got {value!r}")
    if minimum is not None:
        valid = result > minimum if strict else result >= minimum
        if not valid:
            operator = ">" if strict else ">="
            raise ValueError(f"{name} must be {operator} {minimum}, got {result}")
    return result


def _point(name: str, value: Sequence[float]) -> Point3D:
    if len(value) != 3:
        raise ValueError(f"{name} must contain exactly three coordinates, got {value!r}")
    return tuple(_finite(f"{name}[{index}]", coordinate)
                 for index, coordinate in enumerate(value))  # type: ignore[return-value]


@dataclass(frozen=True)
class EnergyModelConfig:
    """物理与任务参数。

    默认值沿用 CAPG 的 M300 RTK 设定。转弯功率和转弯角速度属于当前
    合成场景的可调工程假设，应在接入实测飞行日志时重新标定。
    """

    mass_kg: float = 6.3
    battery_wh: float = 548.0
    usable_battery_fraction: float = 0.70
    hover_power_w: float = 600.0
    horizontal_coeff_w_s2_per_m2: float = 5.5
    climb_coeff_w_s_per_m: float = 250.0
    descent_coeff_w_s_per_m: float = 130.0
    min_power_w: float = 300.0
    horizontal_speed_mps: float = 5.0
    vertical_speed_mps: float = 1.0
    horizontal_accel_time_s: float = 1.0
    vertical_accel_time_s: float = 0.5
    turn_power_w: float = 600.0
    turn_rate_deg_per_s: float = 45.0

    def __post_init__(self):
        for name in (
            "mass_kg", "battery_wh", "hover_power_w", "horizontal_coeff_w_s2_per_m2",
            "climb_coeff_w_s_per_m", "descent_coeff_w_s_per_m", "min_power_w",
            "turn_power_w",
        ):
            _finite(name, getattr(self, name), minimum=0.0)
        for name in (
            "horizontal_speed_mps", "vertical_speed_mps", "horizontal_accel_time_s",
            "vertical_accel_time_s", "turn_rate_deg_per_s",
        ):
            _finite(name, getattr(self, name), minimum=0.0, strict=True)
        _finite("usable_battery_fraction", self.usable_battery_fraction, minimum=0.0, strict=True)
        if self.usable_battery_fraction > 1.0:
            raise ValueError("usable_battery_fraction must be <= 1.0")


@dataclass(frozen=True)
class SegmentEnergy:
    """一条三维直线航段的能耗分解。"""

    distance_m: float
    horizontal_distance_m: float
    climb_m: float
    descent_m: float
    duration_s: float
    hover_wh: float
    horizontal_drag_wh: float
    vertical_wh: float
    acceleration_wh: float
    clamp_wh: float
    total_wh: float


@dataclass(frozen=True)
class PathEnergy:
    """一条开放或闭合航线的累计能耗和分量。"""

    segments: tuple[SegmentEnergy, ...]
    distance_m: float
    duration_s: float
    hover_wh: float
    horizontal_drag_wh: float
    vertical_wh: float
    acceleration_wh: float
    clamp_wh: float
    turn_wh: float
    turn_count: int
    total_wh: float
    total_turn_deg: float = 0.0


def _default_config(config: EnergyModelConfig | None) -> EnergyModelConfig:
    return EnergyModelConfig() if config is None else config


def segment_energy(
    start: Sequence[float],
    end: Sequence[float],
    config: EnergyModelConfig | None = None,
) -> SegmentEnergy:
    """计算一条直线航段的四分量功率积分，返回瓦时分解结果。"""
    cfg = _default_config(config)
    p1 = _point("start", start)
    p2 = _point("end", end)
    dx, dy, dz = (b - a for a, b in zip(p1, p2))
    horizontal_distance = hypot(dx, dy)
    vertical_distance = abs(dz)
    distance_m = sqrt(horizontal_distance ** 2 + dz ** 2)
    if distance_m == 0.0:
        return SegmentEnergy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    horizontal_time = horizontal_distance / cfg.horizontal_speed_mps
    vertical_time = vertical_distance / cfg.vertical_speed_mps
    duration = max(horizontal_time, vertical_time)
    horizontal_speed = horizontal_distance / duration
    vertical_speed = vertical_distance / duration

    hover_power = cfg.hover_power_w
    horizontal_power = cfg.horizontal_coeff_w_s2_per_m2 * horizontal_speed ** 2
    if dz > 0.0:
        vertical_power = cfg.climb_coeff_w_s_per_m * vertical_speed
    elif dz < 0.0:
        vertical_power = -cfg.descent_coeff_w_s_per_m * vertical_speed
    else:
        vertical_power = 0.0
    raw_power = hover_power + horizontal_power + vertical_power
    clamp_power = max(0.0, cfg.min_power_w - raw_power)
    seconds_to_hours = 1.0 / 3600.0

    hover_wh = hover_power * duration * seconds_to_hours
    horizontal_drag_wh = horizontal_power * duration * seconds_to_hours
    vertical_wh = vertical_power * duration * seconds_to_hours
    clamp_wh = clamp_power * duration * seconds_to_hours

    horizontal_accel_power = (
        cfg.mass_kg * horizontal_speed ** 2 / cfg.horizontal_accel_time_s
        if horizontal_distance > 0.0 else 0.0
    )
    vertical_accel_power = (
        cfg.mass_kg * vertical_speed ** 2 / cfg.vertical_accel_time_s
        if vertical_distance > 0.0 else 0.0
    )
    acceleration_j = (
        horizontal_accel_power * min(cfg.horizontal_accel_time_s, duration)
        + vertical_accel_power * min(cfg.vertical_accel_time_s, duration)
    )
    acceleration_wh = acceleration_j * seconds_to_hours
    total_wh = hover_wh + horizontal_drag_wh + vertical_wh + acceleration_wh + clamp_wh
    return SegmentEnergy(
        distance_m=distance_m,
        horizontal_distance_m=horizontal_distance,
        climb_m=max(0.0, dz),
        descent_m=max(0.0, -dz),
        duration_s=duration,
        hover_wh=hover_wh,
        horizontal_drag_wh=horizontal_drag_wh,
        vertical_wh=vertical_wh,
        acceleration_wh=acceleration_wh,
        clamp_wh=clamp_wh,
        total_wh=total_wh,
    )


def turn_energy(delta_heading_deg: float, config: EnergyModelConfig | None = None) -> float:
    """按转弯功率与角速度计算一次航向变化的能耗，单位为瓦时。"""
    cfg = _default_config(config)
    angle = abs(_finite("delta_heading_deg", delta_heading_deg))
    duration = angle / cfg.turn_rate_deg_per_s
    return cfg.turn_power_w * duration / 3600.0


def _heading(point_a: Point3D, point_b: Point3D) -> float | None:
    dx, dy = point_b[0] - point_a[0], point_b[1] - point_a[1]
    if hypot(dx, dy) == 0.0:
        return None
    return degrees(atan2(dy, dx))


def _heading_delta(previous: float, current: float) -> float:
    return (current - previous + 180.0) % 360.0 - 180.0


def _continuous_segments(segments, mass_kg):
    """连续扫描按相邻速度的正动能增量计费，制动无能量回收。"""
    previous_xy = previous_z = 0.0
    for segment in segments:
        if not segment.duration_s:
            yield segment
            continue
        speed_xy = segment.horizontal_distance_m / segment.duration_s
        speed_z = (segment.climb_m - segment.descent_m) / segment.duration_s
        # 爬升转下降须先过零速。平面航向变化由独立的转向功率项计入。
        if speed_z * previous_z < 0:
            previous_z = 0.0
        delta_xy = max(0.0, speed_xy**2 - previous_xy**2)
        delta_z = max(0.0, speed_z**2 - previous_z**2)
        kinetic_wh = 0.5 * mass_kg * (delta_xy + delta_z) / 3600.0
        yield replace(segment, acceleration_wh=kinetic_wh,
                      total_wh=segment.total_wh - segment.acceleration_wh + kinetic_wh)
        previous_xy, previous_z = speed_xy, speed_z


def path_energy(
    points: Sequence[Sequence[float]],
    config: EnergyModelConfig | None = None,
    *,
    closed: bool = False,
    continuous: bool = False,
) -> PathEnergy:
    """默认各段独立起步。连续仿地和等高线采样使用 continuous=True。"""
    cfg = _default_config(config)
    if not points:
        raise ValueError("points must contain at least one point")
    normalized = tuple(_point(f"points[{index}]", point) for index, point in enumerate(points))
    pairs = list(zip(normalized, normalized[1:]))
    if closed and normalized[-1] != normalized[0]:
        pairs.append((normalized[-1], normalized[0]))
    segments = tuple(segment_energy(start, end, cfg) for start, end in pairs)
    if continuous:
        segments = tuple(_continuous_segments(segments, cfg.mass_kg))
    # 纯升降与重复点维持上一个航向，直线采样点不构成转弯。
    headings = [angle for a, b in pairs if (angle := _heading(a, b)) is not None]
    if closed and headings:
        headings.append(headings[0])
    turns = [abs(_heading_delta(a, b)) for a, b in zip(headings, headings[1:])]
    total_angle = sum(angle for angle in turns if angle > 1e-8)
    turn_wh = turn_energy(total_angle, cfg)

    return PathEnergy(
        segments=segments,
        distance_m=sum(segment.distance_m for segment in segments),
        duration_s=sum(segment.duration_s for segment in segments) + total_angle / cfg.turn_rate_deg_per_s,
        hover_wh=sum(segment.hover_wh for segment in segments),
        horizontal_drag_wh=sum(segment.horizontal_drag_wh for segment in segments),
        vertical_wh=sum(segment.vertical_wh for segment in segments),
        acceleration_wh=sum(segment.acceleration_wh for segment in segments),
        clamp_wh=sum(segment.clamp_wh for segment in segments),
        turn_wh=turn_wh,
        turn_count=sum(angle > 1e-8 for angle in turns),
        total_turn_deg=total_angle,
        total_wh=sum(segment.total_wh for segment in segments) + turn_wh,
    )


def battery_budget_wh(config: EnergyModelConfig | None = None) -> float:
    """返回可用于单架次规划的电池能量上限。"""
    cfg = _default_config(config)
    return cfg.battery_wh * cfg.usable_battery_fraction

