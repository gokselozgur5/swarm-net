"""Drift-free fixed-period phase-aligned mission tick scheduler."""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class TickOutcome:
    tick_index: int
    fired: bool
    missed_ticks: int
    next_deadline_sec: float
    phase_jitter_sec: float


class MissionIntervalTick:
    """Fixed-period phase-aligned tick scheduler."""

    def __init__(self, period_sec: float, phase_offset_sec: float = 0.0) -> None:
        if not math.isfinite(period_sec) or period_sec <= 0.0:
            raise ValueError("period_sec must be finite and > 0")
        if not math.isfinite(phase_offset_sec):
            raise ValueError("phase_offset_sec must be finite")
        self.period_sec = float(period_sec)
        self.phase_offset_sec = float(phase_offset_sec)
        self._last_time_sec: Optional[float] = None
        self._last_tick_index: Optional[int] = None

    def step(self, now_sec: float) -> TickOutcome:
        if not math.isfinite(now_sec):
            raise ValueError("now_sec must be finite")
        if self._last_time_sec is not None and now_sec < self._last_time_sec:
            raise ValueError("clock moved backward")
        self._last_time_sec = float(now_sec)
        elapsed = now_sec - self.phase_offset_sec
        if elapsed < 0.0:
            return TickOutcome(0, False, 0, self.phase_offset_sec, 0.0)
        ratio = elapsed / self.period_sec
        whole = math.floor(ratio)
        nxt = whole + 1.0
        if 0.0 < nxt - ratio <= 1e-9:
            ratio = nxt
        idx = math.floor(ratio)
        scheduled = self.phase_offset_sec + idx * self.period_sec
        next_deadline = self.phase_offset_sec + (idx + 1) * self.period_sec
        if self._last_tick_index is None:
            fired, missed = True, idx
        elif idx > self._last_tick_index:
            fired, missed = True, idx - self._last_tick_index - 1
        else:
            fired, missed = False, 0
        if fired:
            self._last_tick_index = idx
        return TickOutcome(idx, fired, missed, next_deadline, now_sec - scheduled)
