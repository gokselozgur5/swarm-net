from collections import deque
from dataclasses import dataclass
from enum import IntEnum
import math
from typing import Deque, Optional, Tuple


class TonePriority(IntEnum):
    NORMAL = 0
    HIGH = 1
    ALARM = 2


@dataclass(frozen=True)
class ToneStep:
    freq_hz: float
    duration_ms: float


class BuzzerToneQueue:
    def __init__(self, max_queue_len: int = 16) -> None:
        self._max_queue_len = max(1, int(max_queue_len))
        self._queue: Deque[Tuple[TonePriority, ToneStep]] = deque()
        self._active: Optional[Tuple[TonePriority, ToneStep, float]] = None

    @staticmethod
    def is_valid_step(step: ToneStep) -> bool:
        return (
            math.isfinite(step.freq_hz)
            and step.freq_hz >= 0.0
            and math.isfinite(step.duration_ms)
            and step.duration_ms > 0.0
        )

    @staticmethod
    def is_valid_dt(dt_ms: float) -> bool:
        return math.isfinite(dt_ms) and dt_ms >= 0.0

    def enqueue(self, priority: TonePriority, step: ToneStep) -> bool:
        if not self.is_valid_step(step):
            return False
        if priority == TonePriority.ALARM:
            if self._active is None or self._active[0] < TonePriority.ALARM:
                self._queue = deque((p, s) for p, s in self._queue if p == TonePriority.ALARM)
                self._active = (priority, step, step.duration_ms)
                return True
        if self._active is None:
            self._active = (priority, step, step.duration_ms)
            return True
        if len(self._queue) >= self._max_queue_len:
            return False
        self._queue.append((priority, step))
        return True

    def step(self, dt_ms: float) -> Optional[float]:
        if not self.is_valid_dt(dt_ms):
            return self.active_freq_hz()
        rem_dt = dt_ms
        while self._active is not None:
            p, s, rem = self._active
            if rem > rem_dt:
                self._active = (p, s, rem - rem_dt)
                break
            rem_dt -= rem
            if self._queue:
                np, ns = self._queue.popleft()
                self._active = (np, ns, ns.duration_ms)
            else:
                self._active = None
        return self.active_freq_hz()

    def active_freq_hz(self) -> Optional[float]:
        return self._active[1].freq_hz if self._active is not None else None

    def pending_len(self) -> int:
        return len(self._queue)

    def clear(self) -> None:
        self._queue.clear()
        self._active = None
