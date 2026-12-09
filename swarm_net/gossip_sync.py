"""CRDT LWW-element-set epidemic gossip synchronization."""

from __future__ import annotations

import math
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
        if not math.isfinite(timestamp):
            raise ValueError(f"timestamp must be finite, got {timestamp}")
        if timestamp >= self.add_set.get(element, float("-inf")):
            self.add_set[element] = timestamp

    def remove(self, element: T, timestamp: float) -> None:
        """Record an element removal if timestamp is newer."""
        if not math.isfinite(timestamp):
            raise ValueError(f"timestamp must be finite, got {timestamp}")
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


@dataclass
class GossipSyncNode(Generic[T]):
    """Epidemic gossip synchronization node backed by an LWWElementSet."""

    node_id: str
    state: LWWElementSet[T] = field(default_factory=LWWElementSet)
    fanout: int = 2
    _rng: random.Random = field(default_factory=random.Random, repr=False)

    def set_seed(self, seed: int) -> None:
        """Seed the internal RNG for deterministic peer selection."""
        self._rng.seed(seed)

    def local_add(self, element: T, timestamp: float) -> None:
        """Apply a local addition to this node's CRDT state."""
        self.state.add(element, timestamp)

    def local_remove(self, element: T, timestamp: float) -> None:
        """Apply a local removal to this node's CRDT state."""
        self.state.remove(element, timestamp)

    def select_peers(self, peers: Iterable[GossipSyncNode[T]]) -> List[GossipSyncNode[T]]:
        """Select up to `fanout` distinct peers excluding self."""
        if self.fanout <= 0:
            return []
        candidates = [p for p in peers if p.node_id != self.node_id]
        if len(candidates) <= self.fanout:
            return candidates
        return self._rng.sample(candidates, self.fanout)

    def push_pull(self, peer: GossipSyncNode[T]) -> None:
        """Exchange and merge CRDT states bidirectionally with a peer."""
        self.state.merge(peer.state)
        peer.state.merge(self.state)

    def gossip_round(self, peers: Iterable[GossipSyncNode[T]]) -> List[str]:
        """Run one epidemic gossip round with selected peers."""
        selected = self.select_peers(peers)
        for peer in selected:
            self.push_pull(peer)
        return [p.node_id for p in selected]
