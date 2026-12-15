"""Holt's linear double exponential smoothing forecaster."""

import math


class DoubleExpSmooth:
    """Holt linear double exponential smoothing level and trend forecaster."""

    def __init__(self, alpha: float, beta: float) -> None:
        if not math.isfinite(alpha) or alpha <= 0.0 or alpha > 1.0:
            raise ValueError("alpha must be finite and in (0.0, 1.0]")
        if not math.isfinite(beta) or beta <= 0.0 or beta > 1.0:
            raise ValueError("beta must be finite and in (0.0, 1.0]")
        self.alpha = float(alpha)
        self.beta = float(beta)
        self.level = 0.0
        self.trend = 0.0
        self.initialized = False
        self.count = 0

    def update(self, sample: float) -> tuple[float, float]:
        """Update level and trend with a finite sample."""
        if not math.isfinite(sample):
            raise ValueError("sample must be finite")
        if self.count == 0:
            self.level = float(sample)
            self.trend = 0.0
            self.initialized = True
            self.count = 1
        elif self.count == 1:
            self.trend = float(sample) - self.level
            self.level = float(sample)
            self.count = 2
        else:
            prev_level = self.level
            if float(sample) == prev_level and self.trend == 0.0:
                self.level = float(sample)
            else:
                self.level = self.alpha * float(sample) + (1.0 - self.alpha) * (
                    prev_level + self.trend
                )
                self.trend = self.beta * (self.level - prev_level) + (1.0 - self.beta) * self.trend
            self.count += 1
        return (self.level, self.trend)

    def forecast(self, steps: int) -> float | None:
        """Forecast `steps` ahead from the current level and trend."""
        if self.count == 0:
            return None
        if not math.isfinite(steps):
            raise ValueError("steps must be finite")
        return self.level + self.trend * float(steps)
