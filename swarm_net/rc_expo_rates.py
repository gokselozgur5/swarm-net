"""RC stick deadband, cubic expo, and super-rate angular-velocity setpoint mapper."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RcRateConfig:
    """Configuration for Betaflight/Actual-style RC stick-to-rate mapping."""

    rc_rate_deg_s: float
    expo: float
    super_rate: float
    deadband: float

    def validate(self) -> None:
        """Validate configuration bounds and finiteness."""
        values = (self.rc_rate_deg_s, self.expo, self.super_rate, self.deadband)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("configuration values must be finite")
        if not (0.0 <= self.deadband < 1.0):
            raise ValueError("deadband must lie in [0.0, 1.0)")
        if not (0.0 <= self.expo <= 1.0):
            raise ValueError("expo must lie in [0.0, 1.0]")
        if self.rc_rate_deg_s < 0.0 or not (0.0 <= self.super_rate < 1.0):
            raise ValueError("rc_rate_deg_s must be >= 0.0 and super_rate in [0.0, 1.0)")


def apply_rc_rates(stick: float, cfg: RcRateConfig) -> float:
    """Map a normalized RC stick command ([-1.0, 1.0]) to angular velocity in deg/s."""
    if not math.isfinite(stick):
        raise ValueError("stick input must be finite")
    cfg.validate()
    clamped = max(-1.0, min(1.0, stick))
    abs_stick = abs(clamped)
    if abs_stick <= cfg.deadband:
        return 0.0
    rescaled = (abs_stick - cfg.deadband) / (1.0 - cfg.deadband)
    expo_curve = rescaled * (1.0 - cfg.expo) + (rescaled**3) * cfg.expo
    super_factor = 1.0 / (1.0 - cfg.super_rate * rescaled)
    sign = 1.0 if clamped >= 0.0 else -1.0
    return sign * cfg.rc_rate_deg_s * expo_curve * super_factor
