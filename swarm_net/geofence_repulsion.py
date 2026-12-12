"""Smooth potential-field repulsion near cylindrical and box geofence boundaries."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RepulsionConfig:
    margin_m: float
    gain: float
    max_speed: float


@dataclass(frozen=True)
class CylinderFence:
    cx: float
    cy: float
    radius_m: float


@dataclass(frozen=True)
class Box2DFence:
    min_x: float
    max_x: float
    min_y: float
    max_y: float


def _is_valid_config(cfg: RepulsionConfig) -> bool:
    return (
        math.isfinite(cfg.margin_m)
        and cfg.margin_m > 0.0
        and math.isfinite(cfg.gain)
        and cfg.gain >= 0.0
        and math.isfinite(cfg.max_speed)
        and cfg.max_speed >= 0.0
    )


def _clamp_vec(vx: float, vy: float, max_speed: float) -> tuple[float, float]:
    if not math.isfinite(max_speed):
        raise ValueError("max_speed must be finite")
    speed = math.hypot(vx, vy)
    if speed > max_speed and speed > 0.0:
        scale = max_speed / speed
        return (vx * scale, vy * scale)
    return (vx, vy)


def _axis_repulsion(val: float, min_v: float, max_v: float, cfg: RepulsionConfig) -> float:
    if min_v >= max_v or not math.isfinite(min_v) or not math.isfinite(max_v):
        return 0.0
    d_low = val - min_v
    d_high = max_v - val
    push_low = cfg.gain * (cfg.margin_m - d_low) / cfg.margin_m if d_low < cfg.margin_m else 0.0
    push_high = cfg.gain * (cfg.margin_m - d_high) / cfg.margin_m if d_high < cfg.margin_m else 0.0
    return push_low - push_high


def compute_repulsion(
    x: float, y: float, fence: CylinderFence | Box2DFence, cfg: RepulsionConfig
) -> tuple[float, float]:
    if not (math.isfinite(x) and math.isfinite(y)) or not _is_valid_config(cfg):
        return (0.0, 0.0)
    if isinstance(fence, CylinderFence):
        if not (math.isfinite(fence.cx) and math.isfinite(fence.cy) and math.isfinite(fence.radius_m)) or fence.radius_m <= 0.0:
            return (0.0, 0.0)
        dx = x - fence.cx
        dy = y - fence.cy
        r = math.hypot(dx, dy)
        dist = fence.radius_m - r
        if dist >= cfg.margin_m or r == 0.0:
            return (0.0, 0.0)
        mag = min(cfg.gain * (cfg.margin_m - dist) / cfg.margin_m, cfg.max_speed)
        return (-dx / r * mag, -dy / r * mag)
    vx = _axis_repulsion(x, fence.min_x, fence.max_x, cfg)
    vy = _axis_repulsion(y, fence.min_y, fence.max_y, cfg)
    return _clamp_vec(vx, vy, cfg.max_speed)
