"""Piecewise-linear temperature-indexed sensor zero-bias calibration table."""

from __future__ import annotations

from bisect import bisect_right
from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class ThermalDriftPoint:
    """Single temperature-to-bias calibration knot."""

    temp_c: float
    bias: float


class ThermalDriftTable:
    """Piecewise-linear temperature-indexed zero-bias table."""

    def __init__(self, points: Sequence[ThermalDriftPoint]) -> None:
        if len(points) < 2:
            raise ValueError("at least two calibration points are required")
        for idx, pt in enumerate(points):
            if not math.isfinite(pt.temp_c) or not math.isfinite(pt.bias):
                raise ValueError("temperature and bias must be finite")
            if idx > 0 and pt.temp_c <= points[idx - 1].temp_c:
                raise ValueError("calibration temperatures must be strictly increasing")
        self._temps = [pt.temp_c for pt in points]
        self._biases = [pt.bias for pt in points]

    def bias_at(self, temp_c: float) -> float:
        """Return interpolated zero-bias at ``temp_c``, clamping out-of-range inputs."""
        if not math.isfinite(temp_c):
            raise ValueError("temp_c must be finite")
        if temp_c <= self._temps[0]:
            return self._biases[0]
        if temp_c >= self._temps[-1]:
            return self._biases[-1]
        upper = bisect_right(self._temps, temp_c)
        lo_t, hi_t = self._temps[upper - 1], self._temps[upper]
        lo_b, hi_b = self._biases[upper - 1], self._biases[upper]
        return lo_b + ((temp_c - lo_t) / (hi_t - lo_t)) * (hi_b - lo_b)

    def correct(self, raw: float, temp_c: float) -> float:
        """Subtract temperature-indexed zero-bias from a raw sensor reading."""
        if not math.isfinite(raw):
            raise ValueError("raw must be finite")
        return raw - self.bias_at(temp_c)

    def max_residual(self, samples: Sequence[ThermalDriftPoint]) -> float:
        """Return maximum absolute residual bias across verification samples."""
        max_err = 0.0
        for sample in samples:
            if not math.isfinite(sample.bias):
                raise ValueError("sample bias must be finite")
            max_err = max(max_err, abs(sample.bias - self.bias_at(sample.temp_c)))
        return max_err
