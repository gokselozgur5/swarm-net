"""6-DOF quaternion Mahony complementary AHRS filter."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class MahonyConfig:
    """Configuration parameters for MahonyAhrsFilter."""

    kp: float = 1.0
    ki: float = 0.05


class MahonyAhrsFilter:
    """6-DOF Mahony complementary filter with PI gyro-bias estimation."""

    def __init__(self, config: MahonyConfig | None = None) -> None:
        self.config = config if config is not None else MahonyConfig()
        if not math.isfinite(self.config.kp) or self.config.kp < 0.0:
            raise ValueError("kp must be finite and non-negative")
        if not math.isfinite(self.config.ki) or self.config.ki < 0.0:
            raise ValueError("ki must be finite and non-negative")
        self.q: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
        self.e_int: list[float] = [0.0, 0.0, 0.0]

    def update(
        self, gyro: tuple[float, float, float], accel: tuple[float, float, float], dt: float
    ) -> tuple[float, float, float, float]:
        """Update attitude quaternion with gyro (rad/s) and accel over dt (s)."""
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        if not all(math.isfinite(v) for v in (*gyro, *accel)):
            raise ValueError("imu readings must be finite")
        gx, gy, gz = gyro
        ax, ay, az = accel
        a_norm = math.sqrt(ax * ax + ay * ay + az * az)
        if 0.0 < a_norm <= 1e-12:
            raise ValueError("accelerometer norm must exceed 1e-12")
        if a_norm > 1e-12:
            ax, ay, az = ax / a_norm, ay / a_norm, az / a_norm
            qw, qx, qy, qz = self.q
            vx = 2.0 * (qx * qz - qw * qy)
            vy = 2.0 * (qw * qx + qy * qz)
            vz = qw * qw - qx * qx - qy * qy + qz * qz
            ex = ay * vz - az * vy
            ey = az * vx - ax * vz
            ez = ax * vy - ay * vx
            self.e_int[0] += self.config.ki * ex * dt
            self.e_int[1] += self.config.ki * ey * dt
            self.e_int[2] += self.config.ki * ez * dt
            gx += self.config.kp * ex + self.e_int[0]
            gy += self.config.kp * ey + self.e_int[1]
            gz += self.config.kp * ez + self.e_int[2]
        qw, qx, qy, qz = self.q
        half_dt = 0.5 * dt
        nw = qw + (-qx * gx - qy * gy - qz * gz) * half_dt
        nx = qx + (qw * gx + qy * gz - qz * gy) * half_dt
        ny = qy + (qw * gy - qx * gz + qz * gx) * half_dt
        nz = qz + (qw * gz + qx * gy - qy * gx) * half_dt
        norm = math.sqrt(nw * nw + nx * nx + ny * ny + nz * nz)
        self.q = (nw / norm, nx / norm, ny / norm, nz / norm)
        return self.q

    def euler_rpy(self) -> tuple[float, float, float]:
        """Return (roll, pitch, yaw) in radians (ZYX intrinsic convention)."""
        w, x, y, z = self.q
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        pitch = math.asin(sinp)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return (roll, pitch, yaw)
