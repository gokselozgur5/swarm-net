"""Swarm mesh congestion control and priority QoS packet dropper."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import IntEnum
import math
from typing import Dict, List, Optional, Sequence, Tuple


class TrafficClass(IntEnum):
    """Strict mesh traffic priority classes (lower value = higher priority)."""

    HEARTBEAT = 0
    CONTROL = 1
    TELEMETRY = 2
    VIDEO = 3


@dataclass(frozen=True)
class MeshPacket:
    """Single queued mesh frame with priority class and byte size."""

    packet_id: str
    traffic_class: TrafficClass
    size_bytes: int
    timestamp_s: float
    source_id: str = ""


@dataclass(frozen=True)
class CongestionConfig:
    """Token-bucket bandwidth budget and priority queue bounds."""

    rate_bytes_per_s: float = 64_000.0
    burst_bytes: float = 16_000.0
    max_queue_packets: int = 64
    max_queue_bytes: int = 65_536
    allow_preemption: bool = True


@dataclass(frozen=True)
class ClassStats:
    """Deterministic per-class forwarding and drop counters."""

    enqueued: int = 0
    forwarded: int = 0
    dropped_queue: int = 0
    dropped_preempted: int = 0
    dropped_budget: int = 0
    bytes_forwarded: int = 0
    bytes_dropped: int = 0
    queued_packets: int = 0
    queued_bytes: int = 0


@dataclass(frozen=True)
class CongestionStats:
    """Aggregate token-bucket and priority-queue QoS snapshot."""

    available_tokens_bytes: float
    queued_packets: int
    queued_bytes: int
    total_forwarded: int
    total_dropped: int
    bytes_forwarded: int
    bytes_dropped: int
    per_class: Dict[TrafficClass, ClassStats]


@dataclass(frozen=True)
class DispatchReport:
    """Deterministic output of a single step/drain cycle."""

    forwarded: Tuple[MeshPacket, ...]
    dropped_packet_ids: Tuple[str, ...]
    stats: CongestionStats
