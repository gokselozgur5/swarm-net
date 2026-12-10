"""Sliding-window Hampel median and MAD outlier detector for UAV telemetry."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from statistics import median

MAD_SCALE_FACTOR: float = 1.4826


@dataclass(frozen=True)
class HampelConfig:
    """Configuration for the sliding-window Hampel outlier filter."""

    window_size: int = 5
    n_sigma: float = 3.0


@dataclass(frozen=True)
class HampelOutput:
    """Result of filtering a single telemetry sample."""

    value: float
    is_outlier: bool
    median: float
    mad_sigma: float


class HampelFilter:
    """Sliding-window Hampel filter using median and scaled MAD."""

    def __init__(self, config: HampelConfig | None = None) -> None:
        cfg = config or HampelConfig()
        if cfg.window_size < 3 or cfg.window_size % 2 == 0:
            raise ValueError("window_size must be an odd integer >= 3")
        if not math.isfinite(cfg.n_sigma) or cfg.n_sigma <= 0.0:
            raise ValueError("n_sigma must be finite and > 0")
        self._config = cfg
        self._window: deque[float] = deque(maxlen=cfg.window_size)

    def reset(self) -> None:
        """Clear all buffered samples."""
        self._window.clear()

    def update(self, sample: float) -> HampelOutput:
        """Push a telemetry sample and return the Hampel-filtered output."""
        if not math.isfinite(sample):
            raise ValueError("sample must be finite")
        self._window.append(float(sample))
        med = float(median(self._window))
        mad_sigma = MAD_SCALE_FACTOR * float(median(abs(x - med) for x in self._window))
        threshold = self._config.n_sigma * mad_sigma
        if len(self._window) < 3:
            is_outlier = False
        elif mad_sigma == 0.0:
            is_outlier = abs(sample - med) > 0.0
        else:
            is_outlier = abs(sample - med) > threshold
        return HampelOutput(
            value=med if is_outlier else float(sample),
            is_outlier=is_outlier,
            median=med,
            mad_sigma=mad_sigma,
        )
