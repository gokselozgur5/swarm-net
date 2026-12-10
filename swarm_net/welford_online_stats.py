"""Numerically-stable streaming Welford online statistics and Chan parallel-merge."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class WelfordStats:
    """Streaming Welford accumulator for mean, variance, min, and max."""

    count: int = 0
    mean: float = 0.0
    m2: float = 0.0
    min_val: float = math.inf
    max_val: float = -math.inf

    def update(self, value: float) -> None:
        """Accumulate a single finite sample using Welford's online algorithm."""
        x = float(value)
        if not math.isfinite(x):
            raise ValueError("sample must be finite")
        self.count += 1
        delta = x - self.mean
        self.mean += delta / self.count
        delta2 = x - self.mean
        self.m2 += delta * delta2
        if x < self.min_val:
            self.min_val = x
        if x > self.max_val:
            self.max_val = x

    def population_variance(self) -> float:
        """Return population variance (m2 / count)."""
        if self.count == 0:
            raise ValueError("insufficient samples")
        return max(0.0, self.m2 / self.count)

    def sample_variance(self) -> float:
        """Return sample variance (m2 / (count - 1))."""
        if self.count < 2:
            raise ValueError("insufficient samples")
        return max(0.0, self.m2 / (self.count - 1))

    def population_std_dev(self) -> float:
        """Return population standard deviation."""
        return math.sqrt(self.population_variance())

    def sample_std_dev(self) -> float:
        """Return sample standard deviation."""
        return math.sqrt(self.sample_variance())

    def merge(self, other: WelfordStats) -> WelfordStats:
        """Merge two accumulators using Chan's parallel-merge formula."""
        if self.count == 0:
            return WelfordStats(other.count, other.mean, other.m2, other.min_val, other.max_val)
        if other.count == 0:
            return WelfordStats(self.count, self.mean, self.m2, self.min_val, self.max_val)
        total = self.count + other.count
        delta = other.mean - self.mean
        mean = self.mean + delta * (other.count / total)
        m2 = self.m2 + other.m2 + delta * delta * (self.count * other.count / total)
        return WelfordStats(
            count=total,
            mean=mean,
            m2=m2,
            min_val=min(self.min_val, other.min_val),
            max_val=max(self.max_val, other.max_val),
        )
