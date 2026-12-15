"""Hamming-windowed sinc linear-phase FIR low-pass filter."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class FirFilterConfig:
    """Configuration for a Hamming-windowed sinc low-pass FIR filter."""

    sample_rate_hz: float
    cutoff_hz: float
    num_taps: int

    def validate(self) -> None:
        if not math.isfinite(self.sample_rate_hz) or self.sample_rate_hz <= 0.0:
            raise ValueError("sample_rate_hz must be finite and strictly positive")
        nyquist = 0.5 * self.sample_rate_hz
        if not math.isfinite(self.cutoff_hz) or self.cutoff_hz <= 0.0 or self.cutoff_hz >= nyquist:
            raise ValueError("cutoff_hz must be finite, positive, and below Nyquist")
        if isinstance(self.num_taps, bool) or self.num_taps < 3 or self.num_taps % 2 == 0:
            raise ValueError("num_taps must be an odd integer >= 3")


class FirWindowFilter:
    """Linear-phase Hamming-windowed sinc FIR low-pass filter with circular buffer."""

    def __init__(self, config: FirFilterConfig) -> None:
        config.validate()
        n = config.num_taps
        m = (n - 1) / 2.0
        fc = config.cutoff_hz / config.sample_rate_hz
        raw_taps: list[float] = []
        for i in range(n):
            k = i - m
            sinc = 2.0 * fc if k == 0.0 else math.sin(2.0 * math.pi * fc * k) / (math.pi * k)
            w = 0.54 - 0.46 * math.cos(2.0 * math.pi * i / (n - 1))
            raw_taps.append(sinc * w)
        gain = sum(raw_taps)
        taps_list = [t / gain for t in raw_taps]
        center = n // 2
        taps_list[center] += 1.0 - sum(taps_list)
        self._taps: tuple[float, ...] = tuple(taps_list)
        self._buffer: list[float] = [0.0] * n
        self._head: int = 0

    @property
    def taps(self) -> tuple[float, ...]:
        return self._taps

    def step(self, sample: float) -> float:
        if not math.isfinite(sample):
            raise ValueError("sample must be finite")
        n = len(self._taps)
        self._buffer[self._head] = sample
        lo = min(self._buffer)
        hi = max(self._buffer)
        if lo == hi:
            acc = lo
        else:
            acc = sum(self._taps[i] * self._buffer[(self._head - i) % n] for i in range(n))
        self._head = (self._head + 1) % n
        return acc

    def reset(self) -> None:
        self._buffer = [0.0] * len(self._taps)
        self._head = 0
