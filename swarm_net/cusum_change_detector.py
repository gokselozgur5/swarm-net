"""Two-sided Page CUSUM sensor drift and step-change detector."""

from enum import Enum
import math


class DriftDirection(str, Enum):
    """Direction of a detected CUSUM step change or bias drift."""

    NONE = "none"
    POSITIVE = "positive"
    NEGATIVE = "negative"


class CusumDetector:
    """Two-sided Page CUSUM cumulative-sum change detector."""

    def __init__(self, target_mean: float, slack: float, threshold: float) -> None:
        if not (math.isfinite(target_mean) and math.isfinite(slack) and math.isfinite(threshold)):
            raise ValueError("target_mean, slack, and threshold must be finite")
        if slack < 0.0:
            raise ValueError("slack must be non-negative")
        if threshold <= 0.0:
            raise ValueError("threshold must be positive")
        self.target_mean = target_mean
        self.slack = slack
        self.threshold = threshold
        self.upper = 0.0
        self.lower = 0.0
        self.samples = 0

    def update(self, value: float) -> DriftDirection:
        """Feed one sample and return any detected drift direction."""
        if not math.isfinite(value):
            raise ValueError("value must be finite")
        diff = value - self.target_mean
        self.upper = max(0.0, self.upper + diff - self.slack)
        self.lower = max(0.0, self.lower - diff - self.slack)
        self.samples += 1
        if self.upper > self.threshold:
            return DriftDirection.POSITIVE
        if self.lower > self.threshold:
            return DriftDirection.NEGATIVE
        return DriftDirection.NONE

    def reset(self) -> None:
        """Reset upper/lower accumulators and sample count to zero."""
        self.upper = 0.0
        self.lower = 0.0
        self.samples = 0
