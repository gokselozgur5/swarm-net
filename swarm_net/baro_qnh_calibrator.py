"""Barometric altimeter QNH calibrator and slow GPS-altitude drift bias estimator."""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class BaroQnhConfig:
    """Configuration for QNH calibration and GPS-altitude bias tracking."""

    std_sea_level_pa: float = 101_325.0
    bias_alpha: float = 0.05
    max_bias_m: float = 150.0


class BaroQnhCalibrator:
    """Stateful QNH pressure calibrator and GPS-altitude drift bias tracker."""

    def __init__(self, config: Optional[BaroQnhConfig] = None) -> None:
        cfg = config or BaroQnhConfig()
        std_pa = cfg.std_sea_level_pa if math.isfinite(cfg.std_sea_level_pa) and cfg.std_sea_level_pa > 0.0 else 101_325.0
        alpha = min(cfg.bias_alpha, 1.0) if math.isfinite(cfg.bias_alpha) and cfg.bias_alpha > 0.0 else 0.05
        max_bias = cfg.max_bias_m if math.isfinite(cfg.max_bias_m) and cfg.max_bias_m >= 0.0 else 150.0
        self.config = BaroQnhConfig(std_sea_level_pa=std_pa, bias_alpha=alpha, max_bias_m=max_bias)
        self.qnh_pa: float = std_pa
        self.gps_bias_m: float = 0.0

    @staticmethod
    def _valid_pressure(pressure_pa: float) -> Optional[float]:
        return pressure_pa if math.isfinite(pressure_pa) and pressure_pa > 0.0 else None

    @staticmethod
    def altitude_from_pressure(pressure_pa: float, ref_pa: float) -> Optional[float]:
        """Convert static pressure to altitude in meters using a reference sea-level pressure."""
        if BaroQnhCalibrator._valid_pressure(pressure_pa) is None:
            return None
        if BaroQnhCalibrator._valid_pressure(ref_pa) is None:
            return None
        return 44_330.77 * (1.0 - (pressure_pa / ref_pa) ** 0.190_263_236_5)

    def calibrate_qnh(self, pressure_pa: float, ref_alt_m: float) -> Optional[float]:
        """Calibrate QNH sea-level pressure from static pressure and known reference altitude."""
        if self._valid_pressure(pressure_pa) is None or not math.isfinite(ref_alt_m):
            return None
        base = 1.0 - 2.255_77e-5 * ref_alt_m
        if base <= 0.0:
            return None
        qnh = pressure_pa / (base ** 5.255_88)
        if math.isfinite(qnh) and qnh > 0.0:
            self.qnh_pa = qnh
            return qnh
        return None

    def update_gps_bias(self, pressure_pa: float, gps_alt_m: float) -> Optional[float]:
        """Update slow GPS-altitude drift bias using EMA against QNH-calibrated baro altitude."""
        if not math.isfinite(gps_alt_m):
            return None
        baro_alt = self.altitude_from_pressure(pressure_pa, self.qnh_pa)
        if baro_alt is None:
            return None
        residual = gps_alt_m - baro_alt
        if residual == self.gps_bias_m:
            next_bias = residual
        else:
            next_bias = (
                (1.0 - self.config.bias_alpha) * self.gps_bias_m
                + self.config.bias_alpha * residual
            )
        self.gps_bias_m = max(-self.config.max_bias_m, min(self.config.max_bias_m, next_bias))
        return self.gps_bias_m

    def corrected_altitude(self, pressure_pa: float) -> Optional[float]:
        """Compute QNH- and bias-corrected altitude in meters."""
        baro_alt = self.altitude_from_pressure(pressure_pa, self.qnh_pa)
        if baro_alt is None:
            return None
        return baro_alt + self.gps_bias_m
