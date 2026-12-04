"""6-state 3D position and velocity Extended Kalman Filter (EKF)."""

from __future__ import annotations

import numpy as np


class EKF6State:
    """6-state EKF tracking 3D position [x, y, z] and velocity [vx, vy, vz]."""

    def __init__(
        self,
        initial_state: np.ndarray | None = None,
        initial_cov: np.ndarray | None = None,
        process_noise: float = 0.1,
    ) -> None:
        self.x = (
            np.zeros(6, dtype=float)
            if initial_state is None
            else np.asarray(initial_state, dtype=float).reshape(6)
        )
        self.P = (
            np.eye(6, dtype=float)
            if initial_cov is None
            else np.asarray(initial_cov, dtype=float).reshape(6, 6)
        )
        self.process_noise = float(process_noise)

    def predict(self, dt: float, accel: np.ndarray | None = None) -> np.ndarray:
        """Propagate state and covariance forward by dt seconds."""
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        F = np.eye(6, dtype=float)
        F[0:3, 3:6] = np.eye(3, dtype=float) * dt
        self.x = F @ self.x
        if accel is not None:
            a = np.asarray(accel, dtype=float).reshape(3)
            self.x[0:3] += 0.5 * a * (dt ** 2)
            self.x[3:6] += a * dt
        Q = np.eye(6, dtype=float) * (self.process_noise * dt)
        self.P = F @ self.P @ F.T + Q
        return self.x.copy()
