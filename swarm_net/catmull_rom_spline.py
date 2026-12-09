"""Centripetal 3D Catmull-Rom waypoint-interpolating spline evaluator."""

from dataclasses import dataclass
import math
from typing import Tuple

Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class SplineSample:
    position: Vec3
    tangent: Vec3


def _knot_step(a: Vec3, b: Vec3, alpha: float) -> float:
    d2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2
    return max(math.sqrt(d2) ** alpha, 1e-6)


def _lerp3(a: Vec3, b: Vec3, w: float) -> Vec3:
    return (a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w, a[2] + (b[2] - a[2]) * w)


def _barry_goldman(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, t: float, alpha: float) -> Vec3:
    t0, t1 = 0.0, _knot_step(p0, p1, alpha)
    t2 = t1 + _knot_step(p1, p2, alpha)
    t3 = t2 + _knot_step(p2, p3, alpha)
    tau = t1 + t * (t2 - t1)
    a1 = _lerp3(p0, p1, (tau - t0) / (t1 - t0))
    a2 = _lerp3(p1, p2, (tau - t1) / (t2 - t1))
    a3 = _lerp3(p2, p3, (tau - t2) / (t3 - t2))
    b1 = _lerp3(a1, a2, (tau - t0) / (t2 - t0))
    b2 = _lerp3(a2, a3, (tau - t1) / (t3 - t1))
    return _lerp3(b1, b2, (tau - t1) / (t2 - t1))


def evaluate_segment(
    p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, t: float, alpha: float = 0.5
) -> SplineSample:
    if not (math.isfinite(alpha) and 0.0 <= alpha <= 1.0):
        raise ValueError("alpha must be finite and in [0.0, 1.0]")
    if not (math.isfinite(t) and 0.0 <= t <= 1.0):
        raise ValueError("t must be finite and in [0.0, 1.0]")
    for pt in (p0, p1, p2, p3):
        if not all(math.isfinite(v) for v in pt):
            raise ValueError("waypoint coordinates must be finite")
    pos = _barry_goldman(p0, p1, p2, p3, t, alpha)
    eps = 1e-5
    t_lo, t_hi = max(0.0, t - eps), min(1.0, t + eps)
    p_lo, p_hi = _barry_goldman(p0, p1, p2, p3, t_lo, alpha), _barry_goldman(p0, p1, p2, p3, t_hi, alpha)
    inv = 1.0 / (t_hi - t_lo)
    tan = ((p_hi[0] - p_lo[0]) * inv, (p_hi[1] - p_lo[1]) * inv, (p_hi[2] - p_lo[2]) * inv)
    return SplineSample(position=pos, tangent=tan)
