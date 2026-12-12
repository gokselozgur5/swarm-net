"""GPS spoofing and clock-drift anomaly detector."""
from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional, Tuple


class SpoofStatus(str, Enum):
    NOMINAL = "nominal"
    CHI_SQUARED_ANOMALY = "chi_squared_anomaly"
    VELOCITY_MISMATCH = "velocity_mismatch"
    CLOCK_DRIFT_ANOMALY = "clock_drift_anomaly"
    INVALID_INPUT = "invalid_input"


@dataclass(frozen=True)
class SpoofConfig:
    chi2_threshold: float = 9.21
    max_velocity_delta_mps: float = 15.0
    max_clock_drift_sps: float = 0.005


@dataclass(frozen=True)
class GpsSample:
    pos_innovation_m: Tuple[float, float, float]
    pos_std_m: float
    gps_vel_mps: Tuple[float, float, float]
    ins_vel_mps: Tuple[float, float, float]
    clock_offset_s: float
    dt_s: float


def is_valid_sample(sample: GpsSample) -> bool:
    vals = (*sample.pos_innovation_m, *sample.gps_vel_mps, *sample.ins_vel_mps)
    return (
        all(math.isfinite(v) for v in vals)
        and math.isfinite(sample.pos_std_m) and sample.pos_std_m > 0.0
        and math.isfinite(sample.clock_offset_s)
        and math.isfinite(sample.dt_s) and sample.dt_s > 0.0
    )


class GpsSpoofDetector:
    def __init__(self, config: Optional[SpoofConfig] = None) -> None:
        self.config = config or SpoofConfig()
        self._prev_clock_offset_s: Optional[float] = None

    def evaluate(self, sample: GpsSample) -> SpoofStatus:
        if not is_valid_sample(sample):
            return SpoofStatus.INVALID_INPUT
        inv_var = 1.0 / (sample.pos_std_m ** 2)
        chi2 = sum(d * d * inv_var for d in sample.pos_innovation_m)
        if not math.isfinite(self.config.chi2_threshold):
            raise ValueError("chi2_threshold must be finite")
        if chi2 > self.config.chi2_threshold:
            return SpoofStatus.CHI_SQUARED_ANOMALY
        vel_err = math.sqrt(sum((g - i) ** 2 for g, i in zip(sample.gps_vel_mps, sample.ins_vel_mps)))
        if not math.isfinite(self.config.max_velocity_delta_mps):
            raise ValueError("max_velocity_delta_mps must be finite")
        if vel_err > self.config.max_velocity_delta_mps:
            return SpoofStatus.VELOCITY_MISMATCH
        prev = self._prev_clock_offset_s
        self._prev_clock_offset_s = sample.clock_offset_s
        if not math.isfinite(self.config.max_clock_drift_sps):
            raise ValueError("max_clock_drift_sps must be finite")
        if prev is not None and abs(sample.clock_offset_s - prev) / sample.dt_s > self.config.max_clock_drift_sps:
            return SpoofStatus.CLOCK_DRIFT_ANOMALY
        return SpoofStatus.NOMINAL
