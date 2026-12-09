"""Tilt-compensated sonar/laser rangefinder AGL spike-rejecting median filter."""

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SonarAglConfig:
    window_size: int = 5
    min_range_m: float = 0.2
    max_range_m: float = 12.0
    max_tilt_rad: float = 0.5


@dataclass(frozen=True)
class SonarAglOutput:
    raw_slant_m: float
    median_slant_m: float
    agl_m: float
    valid: bool


class SonarAglFilter:
    def __init__(self, config: SonarAglConfig) -> None:
        if config.window_size <= 0:
            raise ValueError("window_size must be positive")
        if (
            not math.isfinite(config.min_range_m)
            or not math.isfinite(config.max_range_m)
            or config.min_range_m < 0.0
            or config.min_range_m >= config.max_range_m
        ):
            raise ValueError("invalid range bounds")
        if (
            not math.isfinite(config.max_tilt_rad)
            or config.max_tilt_rad <= 0.0
            or config.max_tilt_rad >= math.pi / 2.0
        ):
            raise ValueError("invalid max_tilt_rad")
        self.config = config
        self._window: deque[float] = deque(maxlen=config.window_size)

    def reset(self) -> None:
        self._window.clear()

    def update(self, slant_m: float, roll_rad: float, pitch_rad: float) -> SonarAglOutput:
        if not (math.isfinite(slant_m) and math.isfinite(roll_rad) and math.isfinite(pitch_rad)):
            raise ValueError("non-finite input")
        self._window.append(slant_m)
        ordered = sorted(self._window)
        mid = len(ordered) // 2
        median_slant_m = ordered[mid] if len(ordered) % 2 == 1 else 0.5 * (ordered[mid - 1] + ordered[mid])
        cos_tilt = math.cos(roll_rad) * math.cos(pitch_rad)
        agl_m = median_slant_m * cos_tilt
        in_range = self.config.min_range_m <= slant_m <= self.config.max_range_m
        tilt_ok = abs(roll_rad) <= self.config.max_tilt_rad and abs(pitch_rad) <= self.config.max_tilt_rad and cos_tilt > 0.0
        return SonarAglOutput(raw_slant_m=slant_m, median_slant_m=median_slant_m, agl_m=agl_m, valid=in_range and tilt_ok)
