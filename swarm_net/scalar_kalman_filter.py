"""1D constant-velocity Kalman filter with Mahalanobis gating and Joseph-form update."""

from __future__ import annotations

import math
from dataclasses import dataclass


def _check_finite(val: float, name: str) -> float:
    if not math.isfinite(val):
        raise ValueError(f"{name} must be finite")
    return float(val)


def _check_positive(val: float, name: str) -> float:
    v = _check_finite(val, name)
    if v <= 0.0:
        raise ValueError(f"{name} must be positive")
    return v


@dataclass
class ScalarKalmanFilter1D:
    """1D constant-velocity Kalman filter tracking [position, velocity]."""

    pos: float
    vel: float
    pos_var: float
    vel_var: float
    process_accel_var: float
    measurement_var: float
    mahalanobis_gate_sq: float | None = None

    def __post_init__(self) -> None:
        self.pos = _check_finite(self.pos, "pos")
        self.vel = _check_finite(self.vel, "vel")
        p00 = _check_positive(self.pos_var, "pos_var")
        p11 = _check_positive(self.vel_var, "vel_var")
        self.process_accel_var = _check_positive(self.process_accel_var, "process_accel_var")
        self.measurement_var = _check_positive(self.measurement_var, "measurement_var")
        if self.mahalanobis_gate_sq is not None:
            self.mahalanobis_gate_sq = _check_positive(self.mahalanobis_gate_sq, "mahalanobis_gate_sq")
        self.cov = [[p00, 0.0], [0.0, p11]]

    def predict(self, dt: float) -> None:
        dt = _check_positive(dt, "dt")
        self.pos += self.vel * dt
        p00, p01 = self.cov[0]
        p10, p11 = self.cov[1]
        dt2, q = dt * dt, self.process_accel_var
        dt3 = dt2 * dt
        self.cov = [
            [p00 + dt * (p10 + p01) + dt2 * p11 + 0.25 * q * dt2 * dt2, p01 + dt * p11 + 0.5 * q * dt3],
            [p10 + dt * p11 + 0.5 * q * dt3, p11 + q * dt2],
        ]

    def update(self, z: float) -> bool:
        z = _check_finite(z, "measurement")
        y = z - self.pos
        r = self.measurement_var
        s = self.cov[0][0] + r
        if self.mahalanobis_gate_sq is not None and (y * y) / s > self.mahalanobis_gate_sq:
            return False
        k0, k1 = self.cov[0][0] / s, self.cov[1][0] / s
        self.pos += k0 * y
        self.vel += k1 * y
        a, c = 1.0 - k0, -k1
        p = self.cov
        t00, t01 = a * p[0][0], a * p[0][1]
        t10, t11 = c * p[0][0] + p[1][0], c * p[0][1] + p[1][1]
        self.cov = [
            [t00 * a + k0 * r * k0, t00 * c + t01 + k0 * r * k1],
            [t10 * a + k1 * r * k0, t10 * c + t11 + k1 * r * k1],
        ]
        return True
