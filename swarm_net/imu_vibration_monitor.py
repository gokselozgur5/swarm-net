from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Tuple


@dataclass(frozen=True)
class VibrationConfig:
    """Configuration for the 3-axis IMU vibration RMS monitor."""

    window_size: int
    rms_warn_mps2: float
    clip_limit_mps2: float


@dataclass(frozen=True)
class VibrationStatus:
    """Snapshot of current vibration RMS and alert flags."""

    rms_xyz: Tuple[float, float, float]
    rms_total: float
    imbalance_alert: bool
    clipping_alert: bool
    sample_count: int


def is_valid_sample(sample: Tuple[float, float, float]) -> bool:
    """Return True if all three acceleration components are finite."""
    return len(sample) == 3 and all(math.isfinite(v) for v in sample)


class VibrationMonitor:
    """Sliding-window 3-axis accelerometer RMS vibration monitor."""

    def __init__(self, config: VibrationConfig) -> None:
        if config.window_size <= 0:
            raise ValueError("window_size must be greater than zero")
        if not math.isfinite(config.rms_warn_mps2) or config.rms_warn_mps2 <= 0.0:
            raise ValueError("rms_warn_mps2 must be finite and positive")
        if not math.isfinite(config.clip_limit_mps2) or config.clip_limit_mps2 <= 0.0:
            raise ValueError("clip_limit_mps2 must be finite and positive")
        self._config = config
        self._samples: Deque[Tuple[float, float, float]] = deque(maxlen=config.window_size)

    def push_sample(self, sample: Tuple[float, float, float]) -> VibrationStatus:
        """Push a 3-axis accelerometer sample and return the updated status."""
        if not is_valid_sample(sample):
            raise ValueError("accelerometer sample contains non-finite value")
        self._samples.append(sample)
        return self.status()

    def status(self) -> VibrationStatus:
        """Compute per-axis and total RMS vibration and alert flags."""
        count = len(self._samples)
        if count == 0:
            return VibrationStatus((0.0, 0.0, 0.0), 0.0, False, False, 0)
        sum_sq = [0.0, 0.0, 0.0]
        clipping = False
        for s in self._samples:
            for i in range(3):
                sum_sq[i] += s[i] * s[i]
                if abs(s[i]) >= self._config.clip_limit_mps2:
                    clipping = True
        rms_xyz = (
            math.sqrt(sum_sq[0] / count),
            math.sqrt(sum_sq[1] / count),
            math.sqrt(sum_sq[2] / count),
        )
        rms_total = math.sqrt(sum(v * v for v in rms_xyz))
        return VibrationStatus(
            rms_xyz=rms_xyz,
            rms_total=rms_total,
            imbalance_alert=rms_total >= self._config.rms_warn_mps2,
            clipping_alert=clipping,
            sample_count=count,
        )

    def reset(self) -> None:
        """Clear all buffered samples."""
        self._samples.clear()
