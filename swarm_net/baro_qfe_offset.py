"""Takeoff-field QFE barometric reference calibrator and AGL converter."""

from __future__ import annotations

import math
from dataclasses import dataclass

KELVIN_OFFSET = 273.15
LAPSE_RATE_K_PER_M = 0.0065
HYPSOMETRIC_EXP = 0.1902632365


def _validate_pressure_pa(pressure_pa: float) -> float:
    if not math.isfinite(pressure_pa) or pressure_pa <= 0.0:
        raise ValueError("pressure_pa must be finite and positive")
    return float(pressure_pa)


def _validate_temp_c(temp_c: float) -> float:
    if not math.isfinite(temp_c) or temp_c <= -KELVIN_OFFSET:
        raise ValueError("temp_c must be finite and above -273.15 C")
    return float(temp_c)


@dataclass(frozen=True)
class BaroQfeConfig:
    temp_drift_pa_per_c: float = 0.0
    max_bias_shift_pa: float = 250.0


class BaroQfeCalibrator:
    """Takeoff-field QFE reference calibrator with thermal-drift compensation."""

    def __init__(self, config: BaroQfeConfig | None = None) -> None:
        cfg = config or BaroQfeConfig()
        if not math.isfinite(cfg.temp_drift_pa_per_c) or not math.isfinite(cfg.max_bias_shift_pa) or cfg.max_bias_shift_pa < 0.0:
            raise ValueError("config parameters must be finite and max_bias_shift_pa >= 0")
        self.config = cfg
        self._qfe_pa: float | None = None
        self._ref_temp_c: float | None = None
        self._bias_shift_pa: float = 0.0

    def tare(self, pressure_pa: float, temp_c: float) -> None:
        self._qfe_pa = _validate_pressure_pa(pressure_pa)
        self._ref_temp_c = _validate_temp_c(temp_c)
        self._bias_shift_pa = 0.0

    def apply_bias_shift(self, delta_pa: float) -> float:
        if not math.isfinite(delta_pa):
            raise ValueError("delta_pa must be finite")
        max_b = self.config.max_bias_shift_pa
        self._bias_shift_pa = max(-max_b, min(max_b, self._bias_shift_pa + delta_pa))
        return self._bias_shift_pa

    def agl_meters(self, pressure_pa: float, temp_c: float) -> float:
        p = _validate_pressure_pa(pressure_pa)
        t = _validate_temp_c(temp_c)
        if self._qfe_pa is None or self._ref_temp_c is None:
            raise RuntimeError("QFE reference pressure has not been calibrated")
        drift = self.config.temp_drift_pa_per_c * (t - self._ref_temp_c)
        eff_qfe = _validate_pressure_pa(self._qfe_pa + self._bias_shift_pa + drift)
        t_k = t + KELVIN_OFFSET
        return (t_k / LAPSE_RATE_K_PER_M) * (1.0 - (p / eff_qfe) ** HYPSOMETRIC_EXP)
