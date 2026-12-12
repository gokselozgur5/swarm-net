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
        if initial_state is not None and not np.all(np.isfinite(self.x)):
            raise ValueError("initial_state must be finite")
        self.P = (
            np.eye(6, dtype=float)
            if initial_cov is None
            else np.asarray(initial_cov, dtype=float).reshape(6, 6)
        )
        if initial_cov is not None and not np.all(np.isfinite(self.P)):
            raise ValueError("initial_cov must be finite")
        self.process_noise = float(process_noise)
        if not np.isfinite(self.process_noise):
            raise ValueError("process_noise must be finite")

    def predict(self, dt: float, accel: np.ndarray | None = None) -> np.ndarray:
        """Propagate state and covariance forward by dt seconds."""
        if not np.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be positive")
        F = np.eye(6, dtype=float)
        F[0:3, 3:6] = np.eye(3, dtype=float) * dt
        self.x = F @ self.x
        if accel is not None:
            a = np.asarray(accel, dtype=float).reshape(3)
            if not np.all(np.isfinite(a)):
                raise ValueError("accel must be finite")
            self.x[0:3] += 0.5 * a * (dt ** 2)
            self.x[3:6] += a * dt
        Q = np.eye(6, dtype=float) * (self.process_noise * dt)
        self.P = F @ self.P @ F.T + Q
        return self.x.copy()

    def _update(self, z: np.ndarray, H: np.ndarray, R: np.ndarray) -> np.ndarray:
        """Apply linear Kalman measurement update with Joseph-form covariance."""
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        I_KH = np.eye(6, dtype=float) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        return self.x.copy()

    def update_position(self, z_pos: np.ndarray, R_pos: np.ndarray) -> np.ndarray:
        """Fuse a 3D position measurement [x, y, z]."""
        H = np.zeros((3, 6), dtype=float)
        H[0:3, 0:3] = np.eye(3, dtype=float)
        z = np.asarray(z_pos, dtype=float).reshape(3)
        R = np.asarray(R_pos, dtype=float).reshape(3, 3)
        if not np.all(np.isfinite(z)):
            raise ValueError("position must be finite")
        if not np.all(np.isfinite(R)):
            raise ValueError("position covariance must be finite")
        return self._update(z, H, R)

    def update_velocity(self, z_vel: np.ndarray, R_vel: np.ndarray) -> np.ndarray:
        """Fuse a 3D velocity measurement [vx, vy, vz]."""
        H = np.zeros((3, 6), dtype=float)
        H[0:3, 3:6] = np.eye(3, dtype=float)
        z = np.asarray(z_vel, dtype=float).reshape(3)
        R = np.asarray(R_vel, dtype=float).reshape(3, 3)
        if not np.all(np.isfinite(z)):
            raise ValueError("velocity must be finite")
        if not np.all(np.isfinite(R)):
            raise ValueError("velocity covariance must be finite")
        return self._update(z, H, R)
