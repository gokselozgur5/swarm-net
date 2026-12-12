"""3D hard-iron bias and 3x3 soft-iron matrix magnetometer calibration."""

from dataclasses import dataclass
import math
from typing import Tuple


@dataclass(frozen=True)
class MagCalibrationConfig:
    hard_iron: Tuple[float, float, float]
    soft_iron: Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]
    expected_norm_ut: float
    max_norm_dev_ut: float


@dataclass(frozen=True)
class CalibratedMag:
    raw: Tuple[float, float, float]
    calibrated: Tuple[float, float, float]
    norm_ut: float
    anomaly: bool


class MagCalibrator:
    """Applies 3D hard-iron subtraction, 3x3 soft-iron matrix, and norm anomaly check."""

    def __init__(self, config: MagCalibrationConfig) -> None:
        if len(config.hard_iron) != 3 or not all(math.isfinite(v) for v in config.hard_iron):
            raise ValueError("Invalid hard_iron")
        if len(config.soft_iron) != 3 or any(
            len(row) != 3 or not all(math.isfinite(v) for v in row) for row in config.soft_iron
        ):
            raise ValueError("Invalid soft_iron")
        if not (math.isfinite(config.expected_norm_ut) and config.expected_norm_ut > 0.0):
            raise ValueError("Invalid expected_norm_ut")
        if not (math.isfinite(config.max_norm_dev_ut) and config.max_norm_dev_ut >= 0.0):
            raise ValueError("Invalid max_norm_dev_ut")
        self._config = config

    def calibrate(self, raw: Tuple[float, float, float]) -> CalibratedMag:
        if len(raw) != 3 or not all(math.isfinite(v) for v in raw):
            raise ValueError("Non-finite raw magnetometer reading")
        hard = self._config.hard_iron
        shifted = (raw[0] - hard[0], raw[1] - hard[1], raw[2] - hard[2])
        soft = self._config.soft_iron
        cal = (
            soft[0][0] * shifted[0] + soft[0][1] * shifted[1] + soft[0][2] * shifted[2],
            soft[1][0] * shifted[0] + soft[1][1] * shifted[1] + soft[1][2] * shifted[2],
            soft[2][0] * shifted[0] + soft[2][1] * shifted[1] + soft[2][2] * shifted[2],
        )
        norm_ut = math.sqrt(cal[0] ** 2 + cal[1] ** 2 + cal[2] ** 2)
        anomaly = abs(norm_ut - self._config.expected_norm_ut) > self._config.max_norm_dev_ut
        return CalibratedMag(raw=raw, calibrated=cal, norm_ut=norm_ut, anomaly=anomaly)
