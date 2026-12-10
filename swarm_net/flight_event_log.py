"""Bounded-capacity severity-tagged flight event journal."""

from collections import deque
from dataclasses import dataclass
from enum import IntEnum
import math


class EventSeverity(IntEnum):
    INFO = 0
    WARN = 1
    ERROR = 2
    CRITICAL = 3


@dataclass(frozen=True)
class FlightEvent:
    seq_id: int
    timestamp_s: float
    severity: EventSeverity
    tag: str
    message: str


class FlightEventLog:
    """Bounded FIFO journal with monotonic sequence numbering."""

    def __init__(self, capacity: int) -> None:
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._next_seq = 1
        self._evicted_count = 0
        self._entries: deque[FlightEvent] = deque(maxlen=capacity)

    def record(
        self, timestamp_s: float, severity: EventSeverity, tag: str, message: str
    ) -> int:
        if not math.isfinite(timestamp_s):
            raise ValueError("timestamp_s must be finite")
        if len(self._entries) == self._capacity:
            self._evicted_count += 1
        seq_id = self._next_seq
        self._next_seq += 1
        self._entries.append(
            FlightEvent(seq_id, timestamp_s, severity, tag, message)
        )
        return seq_id

    def query_min_severity(self, min_severity: EventSeverity) -> list[FlightEvent]:
        return [e for e in self._entries if e.severity >= min_severity]

    def __len__(self) -> int:
        return len(self._entries)

    @property
    def evicted_count(self) -> int:
        return self._evicted_count
