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


def validate_congestion_config(cfg: CongestionConfig) -> None:
    """Validate token-bucket rates and queue capacity bounds."""
    if not (math.isfinite(cfg.rate_bytes_per_s) and cfg.rate_bytes_per_s > 0.0):
        raise ValueError("rate_bytes_per_s must be finite and positive")
    if not (math.isfinite(cfg.burst_bytes) and cfg.burst_bytes > 0.0):
        raise ValueError("burst_bytes must be finite and positive")
    if cfg.max_queue_packets < 1 or cfg.max_queue_bytes < 1:
        raise ValueError("queue limits must be positive integers")


def validate_packet(packet: MeshPacket) -> None:
    """Validate packet identifier, class, positive byte size, and timestamp."""
    if not packet.packet_id.strip():
        raise ValueError("packet_id must not be empty")
    if not isinstance(packet.traffic_class, TrafficClass):
        raise ValueError("traffic_class must be a TrafficClass member")
    if packet.size_bytes <= 0:
        raise ValueError("size_bytes must be positive")
    if not math.isfinite(packet.timestamp_s) or packet.timestamp_s < 0.0:
        raise ValueError("timestamp_s must be finite and non-negative")


class TokenBucket:
    """Deterministic byte-budget token bucket with burst capping."""

    def __init__(self, rate_bytes_per_s: float, burst_bytes: float) -> None:
        if not (math.isfinite(rate_bytes_per_s) and rate_bytes_per_s > 0.0):
            raise ValueError("rate_bytes_per_s must be finite and positive")
        if not (math.isfinite(burst_bytes) and burst_bytes > 0.0):
            raise ValueError("burst_bytes must be finite and positive")
        self.rate_bytes_per_s = float(rate_bytes_per_s)
        self.burst_bytes = float(burst_bytes)
        self._tokens_bytes = float(burst_bytes)
        self._last_refill_s: Optional[float] = None

    @property
    def available_bytes(self) -> float:
        """Return currently available byte tokens."""
        return self._tokens_bytes

    def refill(self, now_s: float) -> float:
        """Advance bucket clock to now_s and refill tokens up to burst_bytes."""
        if not math.isfinite(now_s) or now_s < 0.0:
            raise ValueError("now_s must be finite and non-negative")
        if self._last_refill_s is None:
            self._last_refill_s = now_s
            return self._tokens_bytes
        if now_s < self._last_refill_s:
            raise ValueError("now_s must not move backwards")
        elapsed_s = now_s - self._last_refill_s
        self._tokens_bytes = min(self.burst_bytes, self._tokens_bytes + elapsed_s * self.rate_bytes_per_s)
        self._last_refill_s = now_s
        return self._tokens_bytes

    def consume(self, size_bytes: int) -> bool:
        """Consume size_bytes from available tokens if budget allows."""
        if size_bytes <= 0:
            raise ValueError("size_bytes must be positive")
        if self._tokens_bytes < float(size_bytes):
            return False
        self._tokens_bytes = max(0.0, self._tokens_bytes - float(size_bytes))
        return True


_PRIORITY_ORDER: Tuple[TrafficClass, ...] = (
    TrafficClass.HEARTBEAT,
    TrafficClass.CONTROL,
    TrafficClass.TELEMETRY,
    TrafficClass.VIDEO,
)


class PriorityPacketQueue:
    """Strict multi-class priority queue with deterministic QoS eviction."""

    def __init__(self, max_packets: int, max_bytes: int, allow_preemption: bool = True) -> None:
        if max_packets < 1 or max_bytes < 1:
            raise ValueError("max_packets and max_bytes must be positive")
        self.max_packets = max_packets
        self.max_bytes = max_bytes
        self.allow_preemption = allow_preemption
        self._queues: Dict[TrafficClass, deque[MeshPacket]] = {tc: deque() for tc in _PRIORITY_ORDER}
        self._class_bytes: Dict[TrafficClass, int] = {tc: 0 for tc in _PRIORITY_ORDER}
        self._total_packets = 0
        self._total_bytes = 0

    def class_count(self, traffic_class: TrafficClass) -> int:
        """Return queued packet count for a specific traffic class."""
        return len(self._queues[traffic_class])

    def class_bytes(self, traffic_class: TrafficClass) -> int:
        """Return queued byte total for a specific traffic class."""
        return self._class_bytes[traffic_class]

    def peek_highest(self) -> Optional[MeshPacket]:
        """Return the head packet of the highest non-empty priority class."""
        for tc in _PRIORITY_ORDER:
            if self._queues[tc]:
                return self._queues[tc][0]
        return None

    def pop_highest(self) -> Optional[MeshPacket]:
        """Pop and return the head packet of the highest non-empty class."""
        for tc in _PRIORITY_ORDER:
            if self._queues[tc]:
                pkt = self._queues[tc].popleft()
                self._class_bytes[tc] -= pkt.size_bytes
                self._total_packets -= 1
                self._total_bytes -= pkt.size_bytes
                return pkt
        return None

    @property
    def total_packets(self) -> int:
        """Return total number of queued packets across all classes."""
        return self._total_packets

    @property
    def total_bytes(self) -> int:
        """Return total number of queued bytes across all classes."""
        return self._total_bytes

    def _can_preempt_for(self, packet: MeshPacket) -> bool:
        if not self.allow_preemption:
            return False
        evict_pkts = sum(len(self._queues[tc]) for tc in _PRIORITY_ORDER if tc > packet.traffic_class)
        evict_bytes = sum(self._class_bytes[tc] for tc in _PRIORITY_ORDER if tc > packet.traffic_class)
        return (self._total_packets - evict_pkts + 1 <= self.max_packets) and (
            self._total_bytes - evict_bytes + packet.size_bytes <= self.max_bytes
        )

    def _needs_space(self, size_bytes: int) -> bool:
        return self._total_packets + 1 > self.max_packets or self._total_bytes + size_bytes > self.max_bytes

    def _evict_lowest_tail(self, min_class: TrafficClass) -> MeshPacket:
        for tc in reversed(_PRIORITY_ORDER):
            if tc > min_class and self._queues[tc]:
                victim = self._queues[tc].pop()
                self._class_bytes[tc] -= victim.size_bytes
                self._total_packets -= 1
                self._total_bytes -= victim.size_bytes
                return victim
        raise RuntimeError("No lower-priority packet available to evict")

    def push(self, packet: MeshPacket) -> Tuple[bool, List[MeshPacket]]:
        """Enqueue packet or preempt strictly lower-priority tail packets."""
        if packet.size_bytes > self.max_bytes:
            return False, []
        preempted: List[MeshPacket] = []
        if self._needs_space(packet.size_bytes):
            if not self._can_preempt_for(packet):
                return False, []
            while self._needs_space(packet.size_bytes):
                preempted.append(self._evict_lowest_tail(packet.traffic_class))
        self._queues[packet.traffic_class].append(packet)
        self._class_bytes[packet.traffic_class] += packet.size_bytes
        self._total_packets += 1
        self._total_bytes += packet.size_bytes
        return True, preempted
