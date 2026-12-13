"""Online EWMA mean, variance, standard deviation, and z-score anomaly tracker."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class EwmaConfig:
    """Configuration for EwmaVarianceTracker."""

    alpha: float
    z_threshold: float

    def validate(self) -> None:
        if not math.isfinite(self.alpha) or self.alpha <= 0.0 or self.alpha > 1.0:
            raise ValueError(f"alpha must be finite and in (0, 1], got {self.alpha}")
        if not math.isfinite(self.z_threshold) or self.z_threshold <= 0.0:
            raise ValueError(f"z_threshold must be finite and > 0, got {self.z_threshold}")


@dataclass(frozen=True)
class EwmaReading:
    """Snapshot returned after each sample update."""

    mean: float
    variance: float
    std_dev: float
    z_score: float
    is_anomaly: bool
    count: int


class EwmaVarianceTracker:
    """Online EWMA mean, variance, standard deviation, and z-score anomaly detector."""

    def __init__(self, config: EwmaConfig) -> None:
        config.validate()
        self.config = config
        self._mean = 0.0
        self._variance = 0.0
        self._count = 0

    def reset(self) -> None:
        self._mean = 0.0
        self._variance = 0.0
        self._count = 0

    @property
    def count(self) -> int:
        return self._count

    def update(self, sample: float) -> EwmaReading:
        if not math.isfinite(sample):
            raise ValueError(f"sample must be finite, got {sample}")
        if self._count == 0:
            self._mean = float(sample)
            self._variance = 0.0
            self._count = 1
            return EwmaReading(self._mean, 0.0, 0.0, 0.0, False, 1)
        diff = sample - self._mean
        incr = self.config.alpha * diff
        self._mean += incr
        self._variance = max(0.0, (1.0 - self.config.alpha) * (self._variance + diff * incr))
        self._count += 1
        std_dev = math.sqrt(self._variance)
        if 0.0 < std_dev <= 1e-12:
            raise ValueError("standard deviation must exceed 1e-12")
        z_score = (sample - self._mean) / std_dev if std_dev > 1e-12 else 0.0
        return EwmaReading(self._mean, self._variance, std_dev, z_score, abs(z_score) >= self.config.z_threshold, self._count)
