"""IMU pre-integration for delta-p, delta-v, and delta-q."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]  # (w, x, y, z)


def quat_mul(q1: Quat, q2: Quat) -> Quat:
    """Multiply two unit quaternions (w, x, y, z)."""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def quat_from_rotvec(rv: Vec3) -> Quat:
    """Convert a rotation vector (rad) to a unit quaternion (w, x, y, z)."""
    angle = math.sqrt(rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2])
    if angle < 1e-12:
        return (1.0, 0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2])
    half = 0.5 * angle
    s = math.sin(half) / angle
    return (math.cos(half), rv[0] * s, rv[1] * s, rv[2] * s)


def quat_rotate(q: Quat, v: Vec3) -> Vec3:
    """Rotate 3D vector v by unit quaternion q."""
    qw, qx, qy, qz = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )
