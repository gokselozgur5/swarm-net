from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class WindowSnapshot:
    """Snapshot of the current sliding-window statistics."""

    count: int
    sum: float
    mean: float
    min: float | None
    max: float | None


class SlidingWindowSum:
    """Fixed-size O(1) sliding-window sum, mean, and min/max tracker."""

    def __init__(self, capacity: int) -> None:
        if not math.isfinite(capacity) or capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._ring: deque[float] = deque()
        self._min_q: deque[tuple[int, float]] = deque()
        self._max_q: deque[tuple[int, float]] = deque()
        self._sum = 0.0
        self._seq = 0

    def push(self, value: float) -> WindowSnapshot:
        """Push a finite sample and return updated O(1) window statistics."""
        if not math.isfinite(value):
            raise ValueError("sample must be finite")
        if len(self._ring) == self._capacity:
            self._sum -= self._ring.popleft()
            expired = self._seq - self._capacity
            if self._min_q and self._min_q[0][0] == expired:
                self._min_q.popleft()
            if self._max_q and self._max_q[0][0] == expired:
                self._max_q.popleft()
        idx = self._seq
        self._seq += 1
        self._ring.append(value)
        self._sum += value
        while self._min_q and self._min_q[-1][1] >= value:
            self._min_q.pop()
        self._min_q.append((idx, value))
        while self._max_q and self._max_q[-1][1] <= value:
            self._max_q.pop()
        self._max_q.append((idx, value))
        return self.snapshot()

    def snapshot(self) -> WindowSnapshot:
        """Return current window statistics without mutating state."""
        count = len(self._ring)
        return WindowSnapshot(
            count=count,
            sum=self._sum,
            mean=0.0 if count == 0 else self._sum / count,
            min=self._min_q[0][1] if self._min_q else None,
            max=self._max_q[0][1] if self._max_q else None,
        )
