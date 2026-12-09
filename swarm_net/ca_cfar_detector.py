"""1D Cell-Averaging Constant False Alarm Rate (CA-CFAR) radar detector."""

from dataclasses import dataclass
import math
from typing import List, Sequence


@dataclass(frozen=True)
class CfarConfig:
    """Configuration for 1D CA-CFAR detector."""

    guard_cells: int
    training_cells: int
    pfa: float


@dataclass(frozen=True)
class CfarDetection:
    """Detected target above the adaptive CFAR threshold."""

    index: int
    signal: float
    threshold: float


def alpha_factor(num_training_cells: int, pfa: float) -> float:
    """Compute CA-CFAR threshold multiplier alpha = N * (P_fa^(-1/N) - 1)."""
    return num_training_cells * (pfa ** (-1.0 / num_training_cells) - 1.0)


def detect_ca_cfar(signal: Sequence[float], config: CfarConfig) -> List[CfarDetection]:
    """Run 1D CA-CFAR detection over a non-negative finite power/magnitude signal."""
    if config.training_cells <= 0 or config.guard_cells < 0:
        raise ValueError("training_cells must be > 0 and guard_cells >= 0")
    if not math.isfinite(config.pfa) or not (0.0 < config.pfa < 1.0):
        raise ValueError("pfa must be finite and in (0, 1)")
    if any(not math.isfinite(v) or v < 0.0 for v in signal):
        raise ValueError("signal samples must be finite and non-negative")

    half_win = config.guard_cells + config.training_cells
    if len(signal) < 2 * half_win + 1:
        return []
    n_train = 2 * config.training_cells
    alpha = alpha_factor(n_train, config.pfa)
    detections: List[CfarDetection] = []
    for i in range(half_win, len(signal) - half_win):
        left_sum = sum(signal[i - half_win : i - config.guard_cells])
        right_sum = sum(signal[i + config.guard_cells + 1 : i + half_win + 1])
        threshold = alpha * (left_sum + right_sum) / n_train
        if signal[i] > threshold:
            detections.append(CfarDetection(index=i, signal=signal[i], threshold=threshold))
    return detections
