import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Set, Tuple


@dataclass(frozen=True)
class FloodDecision:
    forward: bool
    next_ttl: Optional[int] = None
    reason: str = ""


class MeshTtlFloodGuard:
    """Bounded FIFO seen-packet cache with TTL decrementing flood suppression."""

    def __init__(self, capacity: int) -> None:
        if not math.isfinite(capacity):
            raise ValueError("capacity must be finite")
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._order: Deque[Tuple[int, int]] = deque()
        self._seen: Set[Tuple[int, int]] = set()

    @staticmethod
    def validate_ttl(ttl: int) -> int:
        if not math.isfinite(ttl):
            raise ValueError("ttl must be finite")
        if ttl <= 0:
            raise ValueError("ttl must be positive")
        return ttl

    def evaluate(self, origin_id: int, seq: int, ttl: int) -> FloodDecision:
        if not math.isfinite(ttl):
            raise ValueError("ttl must be finite")
        if ttl <= 0:
            return FloodDecision(forward=False, reason="expired")
        key = (origin_id, seq)
        if key in self._seen:
            return FloodDecision(forward=False, reason="duplicate")
        if len(self._order) == self._capacity:
            oldest = self._order.popleft()
            self._seen.remove(oldest)
        self._order.append(key)
        self._seen.add(key)
        return FloodDecision(forward=True, next_ttl=ttl - 1, reason="forward")

    def __len__(self) -> int:
        return len(self._order)
