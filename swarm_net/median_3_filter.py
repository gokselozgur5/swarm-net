"""Branch-minimal 3-point and 5-point streaming median spike-rejection filter."""

from __future__ import annotations

import math


def _median3(a: float, b: float, c: float) -> float:
    return max(min(a, b), min(max(a, b), c))


class Median3Filter:
    """Streaming median filter for high-rate 1 kHz IMU, barometer, and sonar samples."""

    def __init__(self, window: int = 3) -> None:
        if window not in (3, 5):
            raise ValueError("window must be 3 or 5")
        self.window = window
        self._buf: list[float] = [0.0] * window
        self._head = 0
        self._count = 0
        self.last_valid: float | None = None

    def reset(self) -> None:
        """Clear the internal ring buffer and sample history."""
        self._buf = [0.0] * self.window
        self._head = 0
        self._count = 0
        self.last_valid = None

    def update(self, sample: float) -> float:
        """Push one finite sample and return the streaming median."""
        if not math.isfinite(sample):
            raise ValueError("sample must be finite")
        self._buf[self._head] = sample
        self._head = (self._head + 1) % self.window
        if self._count < self.window:
            self._count += 1
        if self._count == 1:
            out = sample
        elif self._count == 2:
            out = 0.5 * (self._buf[0] + self._buf[1])
        elif self._count == 3:
            out = _median3(self._buf[0], self._buf[1], self._buf[2])
        elif self._count == 4:
            ordered = sorted(self._buf[:4])
            out = 0.5 * (ordered[1] + ordered[2])
        else:
            out = sorted(self._buf)[2]
        self.last_valid = out
        return out
