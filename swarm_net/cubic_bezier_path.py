"""3D cubic Bezier trajectory evaluator with curvature and arc length."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Tuple

Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class BezierSample:
    """Evaluated state along a 3D cubic Bezier curve."""

    position: Vec3
    velocity: Vec3
    curvature: float


def _validate_vec3(pt: Vec3) -> Vec3:
    if len(pt) != 3 or not all(math.isfinite(float(v)) for v in pt):
        raise ValueError("Control point must contain three finite floats.")
    return (float(pt[0]), float(pt[1]), float(pt[2]))


def _validate_t(t: float) -> float:
    t_val = float(t)
    if not math.isfinite(t_val) or t_val < 0.0 or t_val > 1.0:
        raise ValueError("Parameter t must be finite and within [0.0, 1.0].")
    return t_val


class CubicBezier3D:
    """3D cubic Bezier curve defined by four control points."""

    def __init__(self, p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3) -> None:
        self.p0 = _validate_vec3(p0)
        self.p1 = _validate_vec3(p1)
        self.p2 = _validate_vec3(p2)
        self.p3 = _validate_vec3(p3)

    def position(self, t: float) -> Vec3:
        """Evaluate 3D position at parameter t."""
        t = _validate_t(t)
        if self.p0 == self.p1 == self.p2 == self.p3:
            return self.p0
        u = 1.0 - t
        b0, b1, b2, b3 = u**3, 3.0 * u**2 * t, 3.0 * u * t**2, t**3
        return tuple(
            b0 * self.p0[i] + b1 * self.p1[i] + b2 * self.p2[i] + b3 * self.p3[i]
            for i in range(3)
        )  # type: ignore[return-value]

    def velocity(self, t: float) -> Vec3:
        """Evaluate first derivative (tangent velocity) at parameter t."""
        t = _validate_t(t)
        u = 1.0 - t
        c0, c1, c2 = 3.0 * u**2, 6.0 * u * t, 3.0 * t**2
        return tuple(
            c0 * (self.p1[i] - self.p0[i])
            + c1 * (self.p2[i] - self.p1[i])
            + c2 * (self.p3[i] - self.p2[i])
            for i in range(3)
        )  # type: ignore[return-value]

    def acceleration(self, t: float) -> Vec3:
        """Evaluate second derivative (acceleration) at parameter t."""
        t = _validate_t(t)
        u = 1.0 - t
        return tuple(
            6.0 * u * (self.p2[i] - 2.0 * self.p1[i] + self.p0[i])
            + 6.0 * t * (self.p3[i] - 2.0 * self.p2[i] + self.p1[i])
            for i in range(3)
        )  # type: ignore[return-value]

    def sample(self, t: float) -> BezierSample:
        """Evaluate position, velocity, and curvature kappa at parameter t."""
        pos = self.position(t)
        v = self.velocity(t)
        a = self.acceleration(t)
        cross = (
            v[1] * a[2] - v[2] * a[1],
            v[2] * a[0] - v[0] * a[2],
            v[0] * a[1] - v[1] * a[0],
        )
        v_norm = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
        if 0.0 < v_norm <= 1e-12:
            raise ValueError("velocity norm must exceed 1e-12")
        c_norm = math.sqrt(cross[0] ** 2 + cross[1] ** 2 + cross[2] ** 2)
        curvature = c_norm / (v_norm**3) if v_norm > 1e-12 else 0.0
        return BezierSample(position=pos, velocity=v, curvature=curvature)

    def arc_length(self, steps: int = 20) -> float:
        """Approximate total arc length using composite Simpson's rule."""
        if steps < 2 or steps % 2 != 0:
            raise ValueError("steps must be an even integer >= 2.")
        h = 1.0 / steps
        total = 0.0
        for k in range(steps + 1):
            v = self.velocity(k * h)
            speed = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
            weight = 1.0 if k in (0, steps) else (4.0 if k % 2 == 1 else 2.0)
            total += weight * speed
        return total * h / 3.0
