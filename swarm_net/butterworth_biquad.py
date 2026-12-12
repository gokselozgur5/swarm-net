"""Second-order maximally-flat Butterworth low-pass biquad IIR filter."""

from __future__ import annotations

import math


class ButterworthBiquad:
    """Second-order Butterworth low-pass biquad filter (Direct Form II Transposed)."""

    def __init__(self, sample_rate_hz: float, cutoff_hz: float) -> None:
        if not math.isfinite(sample_rate_hz) or sample_rate_hz <= 0.0:
            raise ValueError("sample_rate_hz must be finite and strictly positive")
        if not math.isfinite(cutoff_hz) or cutoff_hz <= 0.0:
            raise ValueError("cutoff_hz must be finite and strictly positive")
        if cutoff_hz >= 0.5 * sample_rate_hz:
            raise ValueError("cutoff_hz must be strictly below Nyquist frequency")

        k = math.tan(math.pi * cutoff_hz / sample_rate_hz)
        k2 = k * k
        sqrt2_k = math.sqrt(2.0) * k
        norm = 1.0 / (1.0 + sqrt2_k + k2)
        self._b0 = k2 * norm
        self._b1 = 2.0 * self._b0
        self._b2 = self._b0
        self._a1 = 2.0 * (k2 - 1.0) * norm
        self._a2 = (1.0 - sqrt2_k + k2) * norm
        self._z1 = 0.0
        self._z2 = 0.0

    def step(self, x: float) -> float:
        """Process one sample using Direct Form II Transposed."""
        if not math.isfinite(x):
            raise ValueError("input sample must be finite")
        y = self._b0 * x + self._z1
        self._z1 = self._b1 * x - self._a1 * y + self._z2
        self._z2 = self._b2 * x - self._a2 * y
        return y

    def reset(self) -> None:
        """Reset internal delay-line state to zero."""
        self._z1 = 0.0
        self._z2 = 0.0
