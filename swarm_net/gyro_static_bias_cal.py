"""3-axis stationary-motion gyroscope bias calibrator with motion guard."""

from collections import deque
from dataclasses import dataclass
from enum import Enum
import math


class GyroBiasStatus(Enum):
    """Current calibration state after processing a sample."""

    COLLECTING = "collecting"
    CONVERGED = "converged"
    MOTION_DETECTED = "motion_detected"


@dataclass(frozen=True)
class GyroBiasConfig:
    """Configuration for GyroStaticBiasCal."""

    window_size: int
    max_variance: float
    min_samples: int


class GyroStaticBiasCal:
    """3-axis stationary gyroscope bias estimator with variance-based motion reset."""

    def __init__(self, config: GyroBiasConfig) -> None:
        if (
            config.window_size <= 0
            or config.min_samples <= 0
            or not math.isfinite(config.max_variance)
            or config.max_variance <= 0.0
        ):
            raise ValueError("Invalid GyroBiasConfig")
        self.config = config
        self._window: deque[tuple[float, float, float]] = deque(maxlen=config.window_size)
        self._sum = [0.0, 0.0, 0.0]
        self._count = 0
        self._last_bias: tuple[float, float, float] | None = None

    def reset(self) -> None:
        """Clears accumulated samples and convergence state."""
        self._window.clear()
        self._sum = [0.0, 0.0, 0.0]
        self._count = 0
        self._last_bias = None

    def bias(self) -> tuple[float, float, float] | None:
        """Returns the latest converged 3-axis bias estimate, if available."""
        return self._last_bias

    def update(self, sample: tuple[float, float, float]) -> GyroBiasStatus:
        """Processes one 3-axis gyroscope sample and updates bias or resets on motion."""
        if len(sample) != 3 or any(not math.isfinite(v) for v in sample):
            raise ValueError("Sample must contain 3 finite floats")
        if len(self._window) == self.config.window_size:
            old = self._window.popleft()
            for i in range(3):
                self._sum[i] -= old[i]
        s = (float(sample[0]), float(sample[1]), float(sample[2]))
        self._window.append(s)
        for i in range(3):
            self._sum[i] += s[i]
        self._count += 1
        n = float(len(self._window))
        mean = (self._sum[0] / n, self._sum[1] / n, self._sum[2] / n)
        xs = [sample[0] for sample in self._window]
        if min(xs) == max(xs):
            mean = (min(xs), mean[1], mean[2])
        ys = [sample[1] for sample in self._window]
        if min(ys) == max(ys):
            mean = (mean[0], min(ys), mean[2])
        zs = [sample[2] for sample in self._window]
        if min(zs) == max(zs):
            mean = (mean[0], mean[1], min(zs))
        if len(self._window) >= 2:
            var = [sum((x[i] - mean[i]) ** 2 for x in self._window) / n for i in range(3)]
            if any(v > self.config.max_variance for v in var):
                self.reset()
                return GyroBiasStatus.MOTION_DETECTED
        if self._count >= self.config.min_samples:
            self._last_bias = mean
            return GyroBiasStatus.CONVERGED
        return GyroBiasStatus.COLLECTING
