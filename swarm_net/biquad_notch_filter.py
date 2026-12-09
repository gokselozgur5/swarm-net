"""2nd-order Direct Form II transposed biquad notch filter for IMU gyro noise."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class BiquadNotchFilter:
    """2nd-order DF-II transposed biquad notch filter with dynamic retuning."""

    sample_rate_hz: float
    center_freq_hz: float
    q_factor: float

    def __post_init__(self) -> None:
        self._validate(self.sample_rate_hz, self.center_freq_hz, self.q_factor)
        self._z1 = 0.0
        self._z2 = 0.0
        self._compute_coefficients()

    @staticmethod
    def _validate(sample_rate_hz: float, center_freq_hz: float, q_factor: float) -> None:
        if not math.isfinite(sample_rate_hz) or sample_rate_hz <= 0.0:
            raise ValueError("sample_rate_hz must be finite and > 0")
        if not math.isfinite(center_freq_hz) or not (0.0 < center_freq_hz < 0.5 * sample_rate_hz):
            raise ValueError("center_freq_hz must be finite and in (0, sample_rate_hz / 2)")
        if not math.isfinite(q_factor) or q_factor <= 0.0:
            raise ValueError("q_factor must be finite and > 0")

    def _compute_coefficients(self) -> None:
        omega = 2.0 * math.pi * self.center_freq_hz / self.sample_rate_hz
        alpha = math.sin(omega) / (2.0 * self.q_factor)
        a0 = 1.0 + alpha
        cos_term = (-2.0 * math.cos(omega)) / a0
        self._b0 = 1.0 / a0
        self._b1 = cos_term
        self._b2 = 1.0 / a0
        self._a1 = cos_term
        self._a2 = (1.0 - alpha) / a0

    def retune(self, center_freq_hz: float, q_factor: float) -> None:
        self._validate(self.sample_rate_hz, center_freq_hz, q_factor)
        self.center_freq_hz = center_freq_hz
        self.q_factor = q_factor
        self._compute_coefficients()

    def reset(self) -> None:
        self._z1 = 0.0
        self._z2 = 0.0

    def step(self, x: float) -> float:
        if not math.isfinite(x):
            raise ValueError("input sample must be finite")
        y = self._b0 * x + self._z1
        self._z1 = self._b1 * x - self._a1 * y + self._z2
        self._z2 = self._b2 * x - self._a2 * y
        return y
