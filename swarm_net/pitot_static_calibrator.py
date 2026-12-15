"""Pitot-static differential pressure calibrator and IAS/CAS converter."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable


@dataclass
class PitotCalibratorConfig:
    """Configuration parameters for pitot-static airspeed calibration."""

    air_density_kg_m3: float = 1.225
    installation_scale: float = 1.0
    zero_offset_pa: float = 0.0


class PitotStaticCalibrator:
    """Converts differential pressure to IAS and CAS with bias and scale calibration."""

    def __init__(self, config: PitotCalibratorConfig | None = None) -> None:
        cfg = config if config is not None else PitotCalibratorConfig()
        if not (
            math.isfinite(cfg.air_density_kg_m3)
            and math.isfinite(cfg.installation_scale)
            and math.isfinite(cfg.zero_offset_pa)
        ):
            raise ValueError("Configuration parameters must be finite.")
        if cfg.air_density_kg_m3 <= 0.0:
            raise ValueError("air_density_kg_m3 must be positive.")
        if cfg.installation_scale <= 0.0:
            raise ValueError("installation_scale must be positive.")
        self.config = cfg

    def calibrate_zero_offset(self, static_samples_pa: Iterable[float]) -> float:
        """Updates zero-offset bias from the mean of finite static pressure samples."""
        samples = list(static_samples_pa)
        if not samples or any(not math.isfinite(s) for s in samples):
            raise ValueError("static_samples_pa must be non-empty and finite.")
        self.config.zero_offset_pa = sum(samples) / len(samples)
        if min(samples) == max(samples):
            self.config.zero_offset_pa = min(samples)
        return self.config.zero_offset_pa

    def corrected_dynamic_pressure_pa(self, raw_diff_pa: float) -> float:
        """Returns zero-offset corrected and non-negative clamped dynamic pressure in Pa."""
        if not math.isfinite(raw_diff_pa):
            raise ValueError("raw_diff_pa must be finite.")
        return max(0.0, raw_diff_pa - self.config.zero_offset_pa)

    def indicated_airspeed_mps(self, raw_diff_pa: float) -> float:
        """Computes indicated airspeed (IAS) in m/s from zero-offset corrected pressure."""
        q_pa = self.corrected_dynamic_pressure_pa(raw_diff_pa)
        return math.sqrt(2.0 * q_pa / self.config.air_density_kg_m3)

    def calibrated_airspeed_mps(self, raw_diff_pa: float) -> float:
        """Computes calibrated airspeed (CAS) in m/s with installation-error scale."""
        q_pa = self.corrected_dynamic_pressure_pa(raw_diff_pa) * self.config.installation_scale
        return math.sqrt(2.0 * q_pa / self.config.air_density_kg_m3)
