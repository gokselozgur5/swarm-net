"""3-axis camera gimbal stabilization and ENU target-lock controller."""

from __future__ import annotations

from dataclasses import dataclass
import math

from swarm_net.models import Vec3

_EPS = 1e-9
Mat3 = tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def wrap_angle_rad(angle_rad: float) -> float:
    """Wrap finite angle in radians into [-pi, pi)."""
    _require_finite(angle_rad, "angle_rad")
    return ((angle_rad + math.pi) % (2.0 * math.pi)) - math.pi


def shortest_angle_diff_rad(target_rad: float, current_rad: float) -> float:
    """Return signed shortest angular difference (target - current) in [-pi, pi)."""
    _require_finite(target_rad, "target_rad")
    _require_finite(current_rad, "current_rad")
    return wrap_angle_rad(target_rad - current_rad)


def clamp_with_flag(value: float, low: float, high: float) -> tuple[float, bool]:
    """Clamp finite value to [low, high] and report whether clamping occurred."""
    _require_finite(value, "value")
    if low > high:
        raise ValueError("Require low <= high")
    if value < low:
        return low, True
    if value > high:
        return high, True
    return value, False
