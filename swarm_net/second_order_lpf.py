"""2nd-order critically-damped PT2 low-pass filter for gyro and D-term denoising."""

from __future__ import annotations

import math


def _validate_positive_finite(value: float, name: str) -> float:
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{name} must be finite and > 0, got {value!r}")
    return val


class SecondOrderLpf:
    """2nd-order critically-damped PT2 low-pass filter with dynamic cutoff retuning."""

    def __init__(self, cutoff_hz: float, dt_sec: float) -> None:
        self.cutoff_hz = _validate_positive_finite(cutoff_hz, "cutoff_hz")
        self.dt_sec = _validate_positive_finite(dt_sec, "dt_sec")
        self.k = self.compute_pt2_gain(self.cutoff_hz, self.dt_sec)
        self._state1 = 0.0
        self._state2 = 0.0

    @staticmethod
    def compute_pt2_gain(cutoff_hz: float, dt_sec: float) -> float:
        correction = 1.0 / math.sqrt(math.sqrt(2.0) - 1.0)
        rc = 1.0 / (2.0 * math.pi * cutoff_hz * correction)
        return dt_sec / (rc + dt_sec)

    @property
    def output(self) -> float:
        return self._state2

    def step(self, value: float) -> float:
        val = float(value)
        if not math.isfinite(val):
            return self._state2
        self._state1 += self.k * (val - self._state1)
        self._state2 += self.k * (self._state1 - self._state2)
        return self._state2

    def reset(self, value: float = 0.0) -> None:
        val = float(value)
        if math.isfinite(val):
            self._state1 = val
            self._state2 = val

    def set_cutoff_hz(self, cutoff_hz: float) -> None:
        self.cutoff_hz = _validate_positive_finite(cutoff_hz, "cutoff_hz")
        self.k = self.compute_pt2_gain(self.cutoff_hz, self.dt_sec)
