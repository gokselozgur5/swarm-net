"""Deterministic TDMA slot allocator for collision-free mesh scheduling."""

from __future__ import annotations

from dataclasses import dataclass, field
import math


@dataclass(frozen=True)
class TDMAConfig:
    """Configuration for a TDMA superframe."""

    num_slots: int = 16
    slot_duration_ms: float = 10.0

    def __post_init__(self) -> None:
        if isinstance(self.num_slots, bool) or not isinstance(self.num_slots, int) or self.num_slots < 1:
            raise ValueError("num_slots must be a non-bool integer at least 1")
        if not math.isfinite(self.slot_duration_ms) or self.slot_duration_ms <= 0.0:
            raise ValueError("slot_duration_ms must be finite and positive")


@dataclass(frozen=True)
class SlotAssignment:
    """Slot assignment for a single mesh node."""

    node_id: str
    slot: int
    frame_index: int = 0


@dataclass
class TDMASchedule:
    """Collision-free TDMA schedule across a mesh topology."""

    config: TDMAConfig
    assignments: dict[str, int] = field(default_factory=dict)

    def slot_for_node(self, node_id: str) -> int | None:
        """Return the assigned slot index for a node, or None."""
        return self.assignments.get(node_id)

    def nodes_at_slot(self, slot: int) -> list[str]:
        """Return sorted node IDs transmitting in the given slot."""
        normalized = slot % self.config.num_slots
        return sorted(nid for nid, s in self.assignments.items() if s == normalized)

    def utilization(self) -> float:
        """Return fraction of frame slots used by at least one node."""
        if not self.assignments:
            return 0.0
        used = len(set(self.assignments.values()))
        return used / self.config.num_slots


class TDMAScheduler:
    """Two-hop collision-free TDMA slot allocator for mesh networks."""

    def __init__(self, config: TDMAConfig | None = None) -> None:
        self.config = config or TDMAConfig()

    def allocate(self, adjacency: dict[str, set[str]]) -> TDMASchedule:
        """Assign collision-free slots using two-hop greedy coloring."""
        symmetric = self._symmetrize(adjacency)
        assignments: dict[str, int] = {}
        nodes = sorted(symmetric.keys(), key=lambda n: (-len(symmetric[n]), n))
        for node in nodes:
            forbidden = self._two_hop_slots(node, symmetric, assignments)
            slot = self._first_available_slot(forbidden)
            assignments[node] = slot
        return TDMASchedule(config=self.config, assignments=assignments)

    def has_collision(self, schedule: TDMASchedule, adjacency: dict[str, set[str]]) -> bool:
        """Verify whether any one-hop or two-hop neighbors share a slot."""
        symmetric = self._symmetrize(adjacency)
        for node in symmetric:
            slot = schedule.slot_for_node(node)
            if slot is None:
                continue
            for other in self._two_hop_neighbors(node, symmetric):
                if schedule.slot_for_node(other) == slot:
                    return True
        return False

    @staticmethod
    def _symmetrize(adjacency: dict[str, set[str]]) -> dict[str, set[str]]:
        normalized: dict[str, set[str]] = {n: set() for n in adjacency}
        for node, neighbors in adjacency.items():
            for neighbor in neighbors:
                if neighbor == node:
                    continue
                normalized.setdefault(neighbor, set()).add(node)
                normalized[node].add(neighbor)
        return normalized

    def _two_hop_neighbors(self, node: str, adjacency: dict[str, set[str]]) -> set[str]:
        one_hop = adjacency.get(node, set())
        two_hop = set(one_hop)
        for neighbor in one_hop:
            two_hop.update(adjacency.get(neighbor, set()))
        two_hop.discard(node)
        return two_hop

    def _two_hop_slots(
        self,
        node: str,
        adjacency: dict[str, set[str]],
        assignments: dict[str, int],
    ) -> set[int]:
        return {
            assignments[n]
            for n in self._two_hop_neighbors(node, adjacency)
            if n in assignments
        }

    def _first_available_slot(self, forbidden: set[int]) -> int:
        for slot in range(self.config.num_slots):
            if slot not in forbidden:
                return slot
        raise RuntimeError("Insufficient TDMA slots for collision-free schedule")
