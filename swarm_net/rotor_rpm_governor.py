"""Closed-loop ESC rotor RPM droop compensator with slew-rate limit and anti-windup."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GovernorConfig:
    """Configuration parameters for the rotor RPM governor."""

    kp: float
    ki: float
    min_throttle: float
    max_throttle: float
    max_slew_per_sec: float


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class RotorRpmGovernor:
    """Closed-loop PI rotor RPM governor with slew-rate limit and anti-windup."""

    def __init__(self, config: GovernorConfig, initial_throttle: float = 0.0) -> None:
        ok = (
            math.isfinite(config.kp) and config.kp >= 0.0
            and math.isfinite(config.ki) and config.ki >= 0.0
            and math.isfinite(config.min_throttle) and math.isfinite(config.max_throttle)
            and config.min_throttle <= config.max_throttle
            and math.isfinite(config.max_slew_per_sec) and config.max_slew_per_sec >= 0.0
            and math.isfinite(initial_throttle)
        )
        if not ok:
            raise ValueError("Invalid governor configuration or initial throttle")
        self.config = config
        self.integral = 0.0
        self.last_throttle = _clamp(initial_throttle, config.min_throttle, config.max_throttle)

    def reset(self, throttle: float) -> None:
        """Reset integrator state and set last throttle output."""
        if not math.isfinite(throttle):
            raise ValueError("Non-finite throttle")
        self.integral = 0.0
        self.last_throttle = _clamp(throttle, self.config.min_throttle, self.config.max_throttle)

    def step(self, target_rpm: float, measured_rpm: float, base_throttle: float, dt: float) -> float:
        """Advance governor by dt seconds and return clamped throttle."""
        if not (math.isfinite(target_rpm) and math.isfinite(measured_rpm) and math.isfinite(base_throttle)):
            raise ValueError("Non-finite input")
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        error = target_rpm - measured_rpm
        next_integral = self.integral + error * dt
        candidate = base_throttle + self.config.kp * error + self.config.ki * next_integral
        if not ((candidate > self.config.max_throttle and error > 0.0) or (candidate < self.config.min_throttle and error < 0.0)):
            self.integral = next_integral
        raw = base_throttle + self.config.kp * error + self.config.ki * self.integral
        max_delta = self.config.max_slew_per_sec * dt
        slewed = _clamp(raw, self.last_throttle - max_delta, self.last_throttle + max_delta)
        self.last_throttle = _clamp(slewed, self.config.min_throttle, self.config.max_throttle)
        return self.last_throttle
