"""Unit-quaternion shortest-arc SLERP, geodesic distance, and slew stepper."""

import math
from typing import Tuple

Quat = Tuple[float, float, float, float]


def normalize_quat(q: Quat) -> Quat:
    """Validate finiteness and normalize a quaternion (w, x, y, z)."""
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError("Quaternion must contain 4 finite floats")
    norm = math.sqrt(sum(v * v for v in q))
    if norm <= 1e-12:
        raise ValueError("Quaternion norm must be positive")
    return (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm)


def quat_slerp(q0: Quat, q1: Quat, t: float) -> Quat:
    """Shortest-arc SLERP between two quaternions with NLERP fallback."""
    if not math.isfinite(t) or t < 0.0 or t > 1.0:
        raise ValueError("Interpolation parameter t must be in [0.0, 1.0]")
    a = normalize_quat(q0)
    b = normalize_quat(q1)
    dot = sum(x * y for x, y in zip(a, b))
    if dot < 0.0:
        b = (-b[0], -b[1], -b[2], -b[3])
        dot = -dot
    if a == b:
        return a
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        return normalize_quat(tuple(x + t * (y - x) for x, y in zip(a, b)))  # type: ignore[arg-type]
    theta = math.acos(dot)
    sin_theta = math.sin(theta)
    w0 = math.sin((1.0 - t) * theta) / sin_theta
    w1 = math.sin(t * theta) / sin_theta
    return normalize_quat(tuple(w0 * x + w1 * y for x, y in zip(a, b)))  # type: ignore[arg-type]


def quat_geodesic_angle(q0: Quat, q1: Quat) -> float:
    """Geodesic angular distance in radians [0, pi] between two quaternions."""
    a = normalize_quat(q0)
    b = normalize_quat(q1)
    if a == b or a == (-b[0], -b[1], -b[2], -b[3]):
        return 0.0
    dot = min(1.0, abs(sum(x * y for x, y in zip(a, b))))
    return 2.0 * math.acos(dot)


def quat_slew_step(q_cur: Quat, q_target: Quat, max_rate: float, dt: float) -> Quat:
    """Constant-rate attitude slew step toward q_target."""
    if not math.isfinite(max_rate) or not math.isfinite(dt) or max_rate < 0.0 or dt < 0.0:
        raise ValueError("max_rate and dt must be finite non-negative numbers")
    angle = quat_geodesic_angle(q_cur, q_target)
    if angle <= 1e-12 or max_rate * dt >= angle:
        return normalize_quat(q_target)
    return quat_slerp(q_cur, q_target, (max_rate * dt) / angle)
