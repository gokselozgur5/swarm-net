"""CRDT LWW-element-set epidemic gossip synchronization."""

from __future__ import annotations

import random
from dataclasses import dataclass, field
from typing import Dict, Generic, Hashable, Iterable, List, Optional, Set, TypeVar

T = TypeVar("T", bound=Hashable)


@dataclass
class LWWElementSet(Generic[T]):
    """Last-Writer-Wins Element Set CRDT with add/remove bias."""

    add_set: Dict[T, float] = field(default_factory=dict)
    remove_set: Dict[T, float] = field(default_factory=dict)

    def add(self, element: T, timestamp: float) -> None:
        """Record an element addition if timestamp is newer."""
        if timestamp >= self.add_set.get(element, float("-inf")):
            self.add_set[element] = timestamp

    def remove(self, element: T, timestamp: float) -> None:
        """Record an element removal if timestamp is newer."""
        if timestamp >= self.remove_set.get(element, float("-inf")):
            self.remove_set[element] = timestamp

    def lookup(self, element: T) -> bool:
        """Return True if element is present (add >= remove on tie)."""
        if element not in self.add_set:
            return False
        add_ts = self.add_set[element]
        rem_ts = self.remove_set.get(element, float("-inf"))
        return add_ts >= rem_ts

    def elements(self) -> Set[T]:
        """Return all currently active elements."""
        return {el for el in self.add_set if self.lookup(el)}

    def merge(self, other: LWWElementSet[T]) -> None:
        """Merge another LWWElementSet into this one in-place."""
        for el, ts in other.add_set.items():
            self.add(el, ts)
        for el, ts in other.remove_set.items():
            self.remove(el, ts)
