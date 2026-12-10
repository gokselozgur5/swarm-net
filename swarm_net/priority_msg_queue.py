"""Bounded-capacity deterministic priority telemetry message queue."""

from dataclasses import dataclass
from typing import Generic, List, Optional, TypeVar

T = TypeVar("T")


@dataclass(frozen=True)
class PriorityMsg(Generic[T]):
    """Telemetry message ordered by descending priority and ascending sequence."""

    priority: int
    seq: int
    payload: T


class PriorityMsgQueue(Generic[T]):
    """Bounded priority queue with FIFO tie-breaking and lowest-priority drop-on-full."""

    def __init__(self, capacity: int) -> None:
        if capacity <= 0:
            raise ValueError("capacity must be greater than zero")
        self._capacity = capacity
        self._next_seq = 0
        self._dropped = 0
        self._items: List[PriorityMsg[T]] = []

    @property
    def capacity(self) -> int:
        return self._capacity

    @property
    def dropped_count(self) -> int:
        return self._dropped

    def __len__(self) -> int:
        return len(self._items)

    def push(self, priority: int, payload: T) -> Optional[PriorityMsg[T]]:
        """Push a message; on full queue, drop lowest-priority (oldest seq) item."""
        msg = PriorityMsg(priority=priority, seq=self._next_seq, payload=payload)
        self._next_seq += 1
        if len(self._items) < self._capacity:
            self._items.append(msg)
            return None
        self._dropped += 1
        worst_idx = min(range(len(self._items)), key=lambda i: (self._items[i].priority, self._items[i].seq))
        if msg.priority > self._items[worst_idx].priority:
            evicted = self._items[worst_idx]
            self._items[worst_idx] = msg
            return evicted
        return msg

    def pop(self) -> Optional[PriorityMsg[T]]:
        """Pop the highest-priority message, breaking ties by oldest sequence."""
        if not self._items:
            return None
        best_idx = max(range(len(self._items)), key=lambda i: (self._items[i].priority, -self._items[i].seq))
        return self._items.pop(best_idx)
