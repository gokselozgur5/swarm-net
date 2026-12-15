"""Discrete Tustin-discretized first-order lead-lag phase compensator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class LeadLagConfig:
    """Parameters for a first-order lead-lag compensator."""

    tau_zero: float
    tau_pole: float
    dc_gain: float
    dt: float


class LeadLagCompensator:
    """Discrete Tustin-discretized first-order lead-lag phase compensator."""

    def __init__(self, cfg: LeadLagConfig) -> None:
        self._validate_positive_finite(cfg.tau_zero, "tau_zero")
        self._validate_positive_finite(cfg.tau_pole, "tau_pole")
        self._validate_positive_finite(cfg.dc_gain, "dc_gain")
        self._validate_positive_finite(cfg.dt, "dt")

        alpha = 2.0 * cfg.tau_zero / cfg.dt
        beta = 2.0 * cfg.tau_pole / cfg.dt
        a0 = beta + 1.0
        self._dc_gain = cfg.dc_gain
        self._b0 = cfg.dc_gain * (alpha + 1.0) / a0
        self._b1 = cfg.dc_gain * (1.0 - alpha) / a0
        self._a1 = (1.0 - beta) / a0
        self._prev_u = 0.0
        self._prev_y = 0.0

    @staticmethod
    def _validate_positive_finite(value: float, name: str) -> None:
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be a positive finite number")

    def step(self, value: float) -> float:
        """Advance the compensator by one sample."""
        if not math.isfinite(value):
            raise ValueError("input must be finite")
        output = self._b0 * value + self._b1 * self._prev_u - self._a1 * self._prev_y
        self._prev_u = value
        self._prev_y = output
        return output

    def dc_gain(self) -> float:
        """Return the steady-state DC gain of the discrete filter."""
        return self._dc_gain

    def reset(self) -> None:
        """Reset internal input and output delay states to zero."""
        self._prev_u = 0.0
        self._prev_y = 0.0
