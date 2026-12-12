from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Generic, Optional, TypeVar

V = TypeVar("V")
_TOMBSTONE = object()


@dataclass(frozen=True)
class LwwEntry(Generic[V]):
    """Single LWW element-map entry with optional tombstone."""

    value: object
    timestamp: int
    node_id: str


class LwwRegisterMap(Generic[V]):
    """Partition-tolerant Last-Write-Wins Element-Map CRDT."""

    def __init__(self, node_id: str) -> None:
        if not node_id or not node_id.strip():
            raise ValueError("node_id must not be empty")
        self.node_id = node_id
        self._entries: dict[str, LwwEntry[V]] = {}

    def _validate_key(self, key: str) -> None:
        if not key or not key.strip():
            raise ValueError("key must not be empty")

    def _validate_timestamp(self, timestamp: int) -> None:
        if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp):
            raise ValueError("timestamp must be a finite real number")

    def _apply(self, key: str, incoming: LwwEntry[V]) -> None:
        cur = self._entries.get(key)
        if cur is None or (incoming.timestamp, incoming.node_id) > (cur.timestamp, cur.node_id):
            self._entries[key] = incoming

    def set(self, key: str, value: V, timestamp: int) -> None:
        """Set key to value at timestamp using this map's node_id."""
        self._validate_key(key)
        self._validate_timestamp(timestamp)
        self._apply(key, LwwEntry(value=value, timestamp=timestamp, node_id=self.node_id))

    def delete(self, key: str, timestamp: int) -> None:
        """Record a tombstone deletion for key at timestamp."""
        self._validate_key(key)
        self._validate_timestamp(timestamp)
        self._apply(key, LwwEntry(value=_TOMBSTONE, timestamp=timestamp, node_id=self.node_id))

    def merge(self, other: LwwRegisterMap[V]) -> None:
        """Merge another LwwRegisterMap into self deterministically."""
        for key, entry in other._entries.items():
            self._apply(key, entry)

    def get(self, key: str) -> Optional[V]:
        """Return the live value for key, or None if absent or tombstoned."""
        entry = self._entries.get(key)
        if entry is None or entry.value is _TOMBSTONE:
            return None
        return entry.value  # type: ignore[return-value]
