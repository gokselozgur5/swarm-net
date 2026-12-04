"""Deterministic TDMA slot allocator for collision-free mesh scheduling."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(frozen=True)
class TDMAConfig:
    """Configuration for a TDMA superframe."""

    num_slots: int = 16
    slot_duration_ms: float = 10.0

    def __post_init__(self) -> None:
        if self.num_slots < 1:
            raise ValueError("num_slots must be at least 1")
        if self.slot_duration_ms <= 0.0:
            raise ValueError("slot_duration_ms must be positive")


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
