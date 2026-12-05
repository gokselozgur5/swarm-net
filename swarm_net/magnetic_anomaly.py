"""In-flight magnetic anomaly detection and heading fallback trigger."""

from __future__ import annotations

from dataclasses import dataclass
import math


def _require_finite(value: float, name: str) -> float:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def _require_positive(value: float, name: str) -> float:
    val = _require_finite(value, name)
    if val <= 0.0:
        raise ValueError(f"{name} must be positive")
    return val


@dataclass(frozen=True)
class MagneticAnomalyConfig:
    """Thresholds and hysteresis settings for magnetometer rejection."""

    norm_enter_ratio: float = 0.12
    norm_exit_ratio: float = 0.06
    inclination_enter_deg: float = 12.0
    inclination_exit_deg: float = 6.0
    severe_norm_ratio: float = 0.35
    enter_confirm_samples: int = 3
    exit_confirm_samples: int = 5
    min_reject_dwell_s: float = 0.5
    min_reference_norm_nt: float = 10000.0

    def __post_init__(self) -> None:
        _require_positive(self.norm_exit_ratio, "norm_exit_ratio")
        _require_positive(self.norm_enter_ratio, "norm_enter_ratio")
        _require_positive(self.severe_norm_ratio, "severe_norm_ratio")
        _require_positive(self.inclination_exit_deg, "inclination_exit_deg")
        _require_positive(self.inclination_enter_deg, "inclination_enter_deg")
        _require_positive(self.min_reference_norm_nt, "min_reference_norm_nt")
        if _require_finite(self.min_reject_dwell_s, "min_reject_dwell_s") < 0.0:
            raise ValueError("min_reject_dwell_s must be non-negative")
        if self.norm_exit_ratio >= self.norm_enter_ratio or self.severe_norm_ratio < self.norm_enter_ratio:
            raise ValueError("require 0 < norm_exit_ratio < norm_enter_ratio <= severe_norm_ratio")
        if self.inclination_exit_deg >= self.inclination_enter_deg or self.inclination_enter_deg > 90.0:
            raise ValueError("require 0 < inclination_exit_deg < inclination_enter_deg <= 90")
        if self.enter_confirm_samples < 1 or self.exit_confirm_samples < 1:
            raise ValueError("confirm sample counts must be >= 1")
