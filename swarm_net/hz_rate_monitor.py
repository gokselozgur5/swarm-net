"""Sliding-window topic frequency, jitter, and staleness monitor."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional


@dataclass(frozen=True)
class HzRateStats:
    """Frequency and inter-arrival jitter statistics for a topic."""

    hz: float
    min_dt_s: float
    max_dt_s: float
    std_dt_s: float
    sample_count: int


class HzRateMonitor:
    """Estimates topic publishing frequency (Hz), jitter, and staleness."""

    def __init__(self, window_size: int, stale_timeout_s: float) -> None:
        if window_size <= 0:
            raise ValueError("window_size must be positive")
        if not math.isfinite(stale_timeout_s) or stale_timeout_s <= 0.0:
            raise ValueError("stale_timeout_s must be finite and positive")
        self._window_size = window_size
        self._stale_timeout_s = stale_timeout_s
        self._last_ts_s: Optional[float] = None
        self._deltas: Deque[float] = deque(maxlen=window_size)

    def record_sample(self, ts_s: float) -> None:
        """Records a message arrival timestamp in seconds."""
        if not math.isfinite(ts_s):
            raise ValueError("timestamp must be finite")
        if self._last_ts_s is not None:
            if ts_s < self._last_ts_s:
                raise ValueError("timestamp must not move backward")
            self._deltas.append(ts_s - self._last_ts_s)
        self._last_ts_s = ts_s

    def stats(self) -> Optional[HzRateStats]:
        """Returns frequency and jitter stats, or None if < 2 samples exist."""
        n = len(self._deltas)
        if n == 0:
            return None
        mean = sum(self._deltas) / n
        var = sum((dt - mean) ** 2 for dt in self._deltas) / n
        hz = (1.0 / mean) if mean > 0.0 else math.inf
        return HzRateStats(
            hz=hz,
            min_dt_s=min(self._deltas),
            max_dt_s=max(self._deltas),
            std_dt_s=math.sqrt(var),
            sample_count=n + 1,
        )

    def is_stale(self, now_s: float) -> bool:
        """Returns True if no sample arrived or now_s - last_ts_s > stale_timeout_s."""
        if not math.isfinite(now_s):
            raise ValueError("now_s must be finite")
        if self._last_ts_s is None:
            return True
        return (now_s - self._last_ts_s) > self._stale_timeout_s
