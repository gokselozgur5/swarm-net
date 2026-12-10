"""State-based Positive-Negative (PN-Counter) CRDT for distributed swarm accounting."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class PnCounterCrdt:
    """State-based PN-Counter CRDT supporting distributed increment, decrement, and merge."""

    positive: dict[str, int] = field(default_factory=dict)
    negative: dict[str, int] = field(default_factory=dict)

    @staticmethod
    def _validate(replica_id: str, delta: int) -> None:
        if not replica_id or not replica_id.strip():
            raise ValueError("replica_id cannot be empty")
        if delta < 0:
            raise ValueError("delta cannot be negative")

    def increment(self, replica_id: str, delta: int = 1) -> None:
        """Increment the positive counter for ``replica_id`` by ``delta``."""
        self._validate(replica_id, delta)
        self.positive[replica_id] = self.positive.get(replica_id, 0) + delta

    def decrement(self, replica_id: str, delta: int = 1) -> None:
        """Decrement the counter for ``replica_id`` by ``delta``."""
        self._validate(replica_id, delta)
        self.negative[replica_id] = self.negative.get(replica_id, 0) + delta

    def value(self) -> int:
        """Return the net counter value (increments minus decrements)."""
        return sum(self.positive.values()) - sum(self.negative.values())

    def merge(self, other: PnCounterCrdt) -> None:
        """Merge ``other`` into ``self`` using elementwise max."""
        for replica, count in other.positive.items():
            self.positive[replica] = max(self.positive.get(replica, 0), count)
        for replica, count in other.negative.items():
            self.negative[replica] = max(self.negative.get(replica, 0), count)
