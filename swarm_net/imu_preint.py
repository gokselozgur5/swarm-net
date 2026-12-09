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


@dataclass(frozen=True)
class ImuSample:
    """Single IMU measurement with accelerometer (m/s^2), gyro (rad/s), and dt (s)."""

    accel: Vec3
    gyro: Vec3
    dt: float


@dataclass
class ImuPreintegrator:
    """Pre-integrates IMU samples into delta-p, delta-v, and delta-q."""

    accel_bias: Vec3 = (0.0, 0.0, 0.0)
    gyro_bias: Vec3 = (0.0, 0.0, 0.0)
    delta_p: Vec3 = (0.0, 0.0, 0.0)
    delta_v: Vec3 = (0.0, 0.0, 0.0)
    delta_q: Quat = (1.0, 0.0, 0.0, 0.0)
    total_dt: float = 0.0

    def reset(self) -> None:
        """Reset accumulated pre-integration state."""
        self.delta_p = (0.0, 0.0, 0.0)
        self.delta_v = (0.0, 0.0, 0.0)
        self.delta_q = (1.0, 0.0, 0.0, 0.0)
        self.total_dt = 0.0

    def integrate(self, sample: ImuSample) -> None:
        """Integrate one IMU sample using midpoint/Euler step."""
        dt = sample.dt
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        if not all(math.isfinite(v) for v in (*sample.accel, *sample.gyro)):
            raise ValueError("accel and gyro components must be finite")
        acc = tuple(a - b for a, b in zip(sample.accel, self.accel_bias))
        gyr = tuple(g - b for g, b in zip(sample.gyro, self.gyro_bias))
        dq_step = quat_from_rotvec((gyr[0] * dt, gyr[1] * dt, gyr[2] * dt))
        acc_world = quat_rotate(self.delta_q, acc)  # type: ignore[arg-type]
        self.delta_p = (
            self.delta_p[0] + self.delta_v[0] * dt + 0.5 * acc_world[0] * dt * dt,
            self.delta_p[1] + self.delta_v[1] * dt + 0.5 * acc_world[1] * dt * dt,
            self.delta_p[2] + self.delta_v[2] * dt + 0.5 * acc_world[2] * dt * dt,
        )
        self.delta_v = (
            self.delta_v[0] + acc_world[0] * dt,
            self.delta_v[1] + acc_world[1] * dt,
            self.delta_v[2] + acc_world[2] * dt,
        )
        self.delta_q = quat_mul(self.delta_q, dq_step)
        self.total_dt += dt
