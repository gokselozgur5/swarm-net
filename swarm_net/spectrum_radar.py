"""Passive RF spectrum waterfall and interference classifier."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class RadarConfig:
    """Configuration parameters for waterfall noise and jammer analysis."""

    window_frames: int = 8
    noise_quantile: float = 0.25
    interference_margin_db: float = 8.0
    wideband_min_hz: float = 5_000_000.0
    wideband_duty_ratio: float = 0.35
    persistence_penalty: float = 0.4

    def __post_init__(self) -> None:
        if self.window_frames < 1:
            raise ValueError("window_frames must be >= 1")
        if not 0.0 < self.noise_quantile <= 0.9:
            raise ValueError("noise_quantile must be in (0, 0.9]")
        if self.interference_margin_db <= 0.0:
            raise ValueError("interference_margin_db must be positive")
        if self.wideband_min_hz <= 0.0:
            raise ValueError("wideband_min_hz must be positive")
        if not 0.0 < self.wideband_duty_ratio <= 1.0:
            raise ValueError("wideband_duty_ratio must be in (0, 1]")
        if not 0.0 <= self.persistence_penalty <= 1.0:
            raise ValueError("persistence_penalty must be in [0, 1]")


@dataclass(frozen=True)
class SpectrumFrame:
    """Single passive RF spectrum sweep frame in dBm per frequency bin."""

    timestamp_s: float
    start_freq_hz: float
    bin_width_hz: float
    powers_dbm: tuple[float, ...]

    def __post_init__(self) -> None:
        if self.start_freq_hz <= 0.0 or self.bin_width_hz <= 0.0:
            raise ValueError("start_freq_hz and bin_width_hz must be positive")
        if not self.powers_dbm or not all(math.isfinite(p) for p in self.powers_dbm):
            raise ValueError("powers_dbm must be non-empty and finite")
