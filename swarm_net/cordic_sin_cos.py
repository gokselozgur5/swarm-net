"""Iterative shift-and-add CORDIC evaluator for embedded flight controllers."""

from __future__ import annotations
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class CordicConfig:
    """Configuration for the CORDIC evaluator."""

    iterations: int = 24


def _validate(iterations: int, *values: float) -> None:
    if not (1 <= iterations <= 52):
        raise ValueError("iterations must be between 1 and 52")
    if any(not math.isfinite(v) for v in values):
        raise ValueError("input values must be finite")


def _cordic_gain(iterations: int) -> float:
    gain = 1.0
    for i in range(iterations):
        gain /= math.sqrt(1.0 + 2.0 ** (-2 * i))
    return gain


def cordic_sin_cos(angle_rad: float, config: CordicConfig | None = None) -> tuple[float, float]:
    """Evaluate (sin, cos) of angle_rad via rotation-mode CORDIC."""
    n = (config or CordicConfig()).iterations
    _validate(n, angle_rad)
    theta = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi
    sign = 1.0
    if theta > math.pi / 2.0:
        theta -= math.pi
        sign = -1.0
    elif theta < -math.pi / 2.0:
        theta += math.pi
        sign = -1.0
    x, y, z = _cordic_gain(n), 0.0, theta
    for i in range(n):
        step = 2.0 ** (-i)
        d = 1.0 if z >= 0.0 else -1.0
        x, y = x - d * y * step, y + d * x * step
        z -= d * math.atan(step)
    return y * sign, x * sign


def cordic_atan2_hypot(y: float, x: float, config: CordicConfig | None = None) -> tuple[float, float]:
    """Evaluate (atan2(y, x), hypot(x, y)) via vectoring-mode CORDIC."""
    n = (config or CordicConfig()).iterations
    _validate(n, x, y)
    if x == 0.0 and y == 0.0:
        return 0.0, 0.0
    offset = 0.0
    vx, vy = x, y
    if vx < 0.0:
        offset = math.pi if vy >= 0.0 else -math.pi
        vx, vy = -vx, -vy
    z = 0.0
    for i in range(n):
        step = 2.0 ** (-i)
        d = -1.0 if vy >= 0.0 else 1.0
        vx, vy = vx - d * vy * step, vy + d * vx * step
        z -= d * math.atan(step)
    return z + offset, vx * _cordic_gain(n)
