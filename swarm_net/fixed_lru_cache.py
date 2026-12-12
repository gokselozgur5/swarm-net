"""Bounded-capacity deterministic LRU cache with hit/miss and eviction stats."""

import math
from collections import OrderedDict
from dataclasses import dataclass
from typing import Generic, Optional, Tuple, TypeVar

K = TypeVar("K")
V = TypeVar("V")


@dataclass(frozen=True)
class LruStats:
    hits: int
    misses: int
    evictions: int
    length: int
    capacity: int

    @property
    def hit_rate(self) -> float:
        total = self.hits + self.misses
        return 0.0 if total == 0 else self.hits / total


class FixedLruCache(Generic[K, V]):
    """Deterministic bounded-capacity Least-Recently-Used key-value cache."""

    def __init__(self, capacity: int) -> None:
        if not math.isfinite(capacity):
            raise ValueError("capacity must be finite")
        if capacity <= 0:
            raise ValueError("LRU cache capacity must be greater than zero")
        self._capacity = capacity
        self._entries: OrderedDict[K, V] = OrderedDict()
        self._hits = 0
        self._misses = 0
        self._evictions = 0

    def __len__(self) -> int:
        return len(self._entries)

    @property
    def capacity(self) -> int:
        return self._capacity

    def get(self, key: K) -> Optional[V]:
        if key not in self._entries:
            self._misses += 1
            return None
        self._hits += 1
        self._entries.move_to_end(key)
        return self._entries[key]

    def put(self, key: K, value: V) -> Optional[Tuple[K, V]]:
        if key in self._entries:
            self._entries[key] = value
            self._entries.move_to_end(key)
            return None
        evicted: Optional[Tuple[K, V]] = None
        if len(self._entries) >= self._capacity:
            evicted = self._entries.popitem(last=False)
            self._evictions += 1
        self._entries[key] = value
        return evicted

    def remove(self, key: K) -> Optional[V]:
        return self._entries.pop(key, None)

    def clear(self) -> None:
        self._entries.clear()

    def stats(self) -> LruStats:
        return LruStats(self._hits, self._misses, self._evictions, len(self._entries), self._capacity)
