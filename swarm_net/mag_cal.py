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
    if not np.all(np.isfinite(arr)):
        raise ValueError("samples must contain finite values")
    return 0.5 * (np.max(arr, axis=0) + np.min(arr, axis=0))


def calibrate_magnetometer(
    samples: np.ndarray,
    target_field: float = 1.0,
) -> MagCalibration:
    """Fit hard-iron offset and soft-iron whitening matrix from 3-axis samples."""
    if not np.isfinite(target_field) or target_field <= 0.0:
        raise ValueError("target_field must be finite and positive")
    arr = np.asarray(samples, dtype=float)
    hard_iron = calibrate_hard_iron(arr)
    if arr.shape[0] < 4:
        raise ValueError("at least 4 samples required for soft-iron fit")
    centered = arr - hard_iron
    cov = np.cov(centered, rowvar=False)
    eigvals, eigvecs = np.linalg.eigh(cov)
    if np.any(eigvals <= 1e-12):
        raise ValueError("degenerate sample distribution for soft-iron fit")
    # Scale by sqrt(3) so uniform sphere covariance (r^2 / 3 * I) maps to target_field.
    inv_sqrt = (target_field / np.sqrt(3.0)) / np.sqrt(eigvals)
    soft_iron = eigvecs @ np.diag(inv_sqrt) @ eigvecs.T
    return MagCalibration(hard_iron=hard_iron, soft_iron=soft_iron)
