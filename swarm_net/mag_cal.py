"""3-axis magnetometer hard-iron and soft-iron calibration."""

from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class MagCalibration:
    """Calibration parameters for a 3-axis magnetometer."""

    hard_iron: np.ndarray
    soft_iron: np.ndarray

    def apply(self, samples: np.ndarray) -> np.ndarray:
        """Apply hard-iron offset removal and soft-iron matrix correction."""
        arr = np.asarray(samples, dtype=float)
        centered = arr - self.hard_iron
        return centered @ self.soft_iron.T


def calibrate_hard_iron(samples: np.ndarray) -> np.ndarray:
    """Estimate 3-axis hard-iron offset using min-max midpoint."""
    arr = np.asarray(samples, dtype=float)
    if arr.ndim != 2 or arr.shape[1] != 3 or arr.shape[0] < 2:
        raise ValueError("samples must have shape (N, 3) with N >= 2")
    return 0.5 * (np.max(arr, axis=0) + np.min(arr, axis=0))
