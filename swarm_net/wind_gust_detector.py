from collections import deque
from dataclasses import dataclass
import math


@dataclass
class WindGustConfig:
    window_size: int = 10
    gust_factor_threshold: float = 1.5
    turbulence_threshold: float = 0.25
    sustain_count: int = 3


@dataclass
class WindGustStatus:
    mean_mps: float
    std_mps: float
    peak_mps: float
    gust_factor: float
    turbulence_intensity: float
    is_gusting: bool
    alert_latched: bool


class WindGustDetector:
    """Sliding-window wind gust detector with turbulence index and alert latch."""

    def __init__(self, config: WindGustConfig | None = None) -> None:
        cfg = config or WindGustConfig()
        if cfg.window_size <= 0 or cfg.sustain_count <= 0:
            raise ValueError("window_size and sustain_count must be positive")
        if (
            not math.isfinite(cfg.gust_factor_threshold)
            or cfg.gust_factor_threshold <= 1.0
            or not math.isfinite(cfg.turbulence_threshold)
            or cfg.turbulence_threshold <= 0.0
        ):
            raise ValueError("invalid gust or turbulence threshold")
        self.config = cfg
        self._window: deque[float] = deque(maxlen=cfg.window_size)
        self._gust_streak = 0
        self._alert_latched = False

    def update(self, speed_mps: float) -> WindGustStatus:
        if not math.isfinite(speed_mps) or speed_mps < 0.0:
            raise ValueError("speed_mps must be finite and non-negative")
        self._window.append(speed_mps)
        n = len(self._window)
        mean_mps = sum(self._window) / n
        if min(self._window) == max(self._window):
            mean_mps = min(self._window)
        if 0.0 < mean_mps <= 1e-9:
            raise ValueError("mean speed must exceed 1e-9")
        std_mps = math.sqrt(sum((x - mean_mps) ** 2 for x in self._window) / n)
        peak_mps = max(self._window)
        gust_factor = peak_mps / mean_mps if mean_mps > 1e-9 else 1.0
        turbulence = std_mps / mean_mps if mean_mps > 1e-9 else 0.0
        is_gusting = (
            gust_factor >= self.config.gust_factor_threshold
            or turbulence >= self.config.turbulence_threshold
        )
        if is_gusting:
            self._gust_streak += 1
            if self._gust_streak >= self.config.sustain_count:
                self._alert_latched = True
        else:
            self._gust_streak = 0
        return WindGustStatus(
            mean_mps, std_mps, peak_mps, gust_factor, turbulence, is_gusting, self._alert_latched
        )

    def reset(self) -> None:
        self._window.clear()
        self._gust_streak = 0
        self._alert_latched = False

    def clear_latch(self) -> None:
        self._alert_latched = False
        self._gust_streak = 0
