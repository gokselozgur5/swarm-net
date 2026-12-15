"""Circular angle arithmetic for UAV navigation."""

from __future__ import annotations

import math
from typing import Sequence

_PI = math.pi
_TWO_PI = math.tau


def _ensure_finite(value: float) -> float:
    val = float(value)
    if not math.isfinite(val):
        raise ValueError("angle input must be finite")
    return val


def wrap_pi(rad: float) -> float:
    """Wrap an angle in radians to [-pi, pi)."""
    r = _ensure_finite(rad)
    wrapped = ((r + _PI) % _TWO_PI) - _PI
    if wrapped >= _PI:
        wrapped -= _TWO_PI
    return wrapped


def wrap_2pi(rad: float) -> float:
    """Wrap an angle in radians to [0.0, 2*pi)."""
    r = _ensure_finite(rad)
    wrapped = r % _TWO_PI
    if wrapped >= _TWO_PI:
        wrapped = 0.0
    return wrapped


def shortest_diff(from_angle: float, to_angle: float) -> float:
    """Return the signed shortest angular difference to_angle - from_angle in [-pi, pi)."""
    f = _ensure_finite(from_angle)
    t = _ensure_finite(to_angle)
    return wrap_pi(t - f)


def lerp_angle(a: float, b: float, t: float) -> float:
    """Interpolate along the shortest arc from a to b with t clamped to [0.0, 1.0]."""
    a_val = _ensure_finite(a)
    b_val = _ensure_finite(b)
    t_val = min(1.0, max(0.0, _ensure_finite(t)))
    if a_val == b_val and -_PI < a_val < _PI:
        return a_val
    return wrap_pi(a_val + shortest_diff(a_val, b_val) * t_val)


def circular_mean(angles: Sequence[float]) -> float:
    """Compute the circular mean of angles in radians."""
    if len(angles) == 0:
        raise ValueError("angles sequence must not be empty")
    sum_sin = 0.0
    sum_cos = 0.0
    first: float | None = None
    all_equal = True
    for angle in angles:
        a = _ensure_finite(angle)
        if first is None:
            first = a
        elif a != first:
            all_equal = False
        sum_sin += math.sin(a)
        sum_cos += math.cos(a)
    if all_equal:
        assert first is not None
        return first
    if math.hypot(sum_sin, sum_cos) < 1e-12:
        raise ValueError("resultant vector is near zero")
    return math.atan2(sum_sin, sum_cos)
