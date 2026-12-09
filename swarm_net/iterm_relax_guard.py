"""High-pass setpoint-rate PID I-term relax attenuator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ItermRelaxConfig:
    """Configuration for ItermRelaxGuard."""

    cutoff_hz: float
    threshold_dps: float

    def __post_init__(self) -> None:
        if not math.isfinite(self.cutoff_hz) or self.cutoff_hz <= 0.0:
            raise ValueError("cutoff_hz must be finite and > 0")
        if not math.isfinite(self.threshold_dps) or self.threshold_dps <= 0.0:
            raise ValueError("threshold_dps must be finite and > 0")


class ItermRelaxGuard:
    """Attenuates PID integral error during rapid setpoint changes."""

    def __init__(self, config: ItermRelaxConfig) -> None:
        self._config = config
        self._lpf_setpoint = 0.0
        self._initialized = False

    def reset(self) -> None:
        """Reset internal low-pass filter state."""
        self._lpf_setpoint = 0.0
        self._initialized = False

    def update(self, setpoint_dps: float, error: float, dt_s: float) -> float:
        """Compute relaxed integral error from setpoint rate, PID error, and timestep."""
        if not math.isfinite(setpoint_dps):
            raise ValueError("setpoint_dps must be finite")
        if not math.isfinite(error):
            raise ValueError("error must be finite")
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be finite and > 0")
        if not self._initialized:
            self._lpf_setpoint = setpoint_dps
            self._initialized = True
            return error
        rc_term = 2.0 * math.pi * self._config.cutoff_hz * dt_s
        alpha = rc_term / (1.0 + rc_term)
        self._lpf_setpoint += alpha * (setpoint_dps - self._lpf_setpoint)
        setpoint_hp = abs(setpoint_dps - self._lpf_setpoint)
        relax_factor = max(0.0, min(1.0, 1.0 - setpoint_hp / self._config.threshold_dps))
        return error * relax_factor
