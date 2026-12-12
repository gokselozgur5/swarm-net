"""Strict-priority and byte-budget QoS packet scheduler for swarm mesh."""

import math
from collections import deque
from dataclasses import dataclass
from enum import IntEnum


class QosPriority(IntEnum):
    """Traffic priority class ordered from highest to lowest."""

    COMMAND = 0
    TELEMETRY = 1
    BULK = 2


@dataclass(frozen=True)
class QosPacket:
    """Queued packet metadata and payload bytes."""

    packet_id: int
    priority: QosPriority
    payload: bytes


class MeshQosQueue:
    """Strict-priority packet scheduler with per-class capacity guards."""

    def __init__(self, max_per_class: int) -> None:
        if not math.isfinite(max_per_class):
            raise ValueError("max_per_class must be finite")
        if max_per_class <= 0:
            raise ValueError("max_per_class must be greater than zero")
        self._max_per_class = max_per_class
        self._queues: dict[QosPriority, deque[QosPacket]] = {
            p: deque() for p in QosPriority
        }

    def __len__(self) -> int:
        return sum(len(q) for q in self._queues.values())

    def enqueue(self, packet: QosPacket) -> None:
        """Enqueue a packet into its priority class if capacity allows."""
        q = self._queues[packet.priority]
        if len(q) >= self._max_per_class:
            raise OverflowError("priority queue capacity reached")
        q.append(packet)

    def dequeue(self) -> QosPacket | None:
        """Dequeue the highest-priority packet available."""
        for p in QosPriority:
            if self._queues[p]:
                return self._queues[p].popleft()
        return None

    def dequeue_budget(self, max_bytes: int) -> list[QosPacket]:
        """Dequeue packets in strict-priority order within the byte budget."""
        if (
            isinstance(max_bytes, bool)
            or not isinstance(max_bytes, (int, float))
            or not math.isfinite(max_bytes)
        ):
            raise ValueError("max_bytes must be a finite real number")
        out: list[QosPacket] = []
        used = 0
        for p in QosPriority:
            q = self._queues[p]
            while q and used + len(q[0].payload) <= max_bytes:
                pkt = q.popleft()
                used += len(pkt.payload)
                out.append(pkt)
        return out
