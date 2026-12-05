"""Fixed-capacity blackbox flight recorder with freeze-on-fault dump."""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
from enum import Enum
import hashlib
import json
import math
from typing import Any


class RecorderState(str, Enum):
    """Lifecycle state of the blackbox flight recorder."""

    ARMED = "armed"
    POST_CAPTURE = "post_capture"
    FROZEN = "frozen"


@dataclass(frozen=True)
class FlightRecorderConfig:
    """Capacity and pre/post-fault window limits for FlightRecorder."""

    capacity: int
    pre_fault_frames: int
    post_fault_frames: int = 0
    vehicle_id: str = "swarm-node"

    def __post_init__(self) -> None:
        if self.capacity < 1:
            raise ValueError("capacity must be >= 1")
        if self.pre_fault_frames < 0 or self.post_fault_frames < 0:
            raise ValueError("pre_fault_frames and post_fault_frames must be >= 0")
        if self.pre_fault_frames + self.post_fault_frames > self.capacity:
            raise ValueError("pre_fault_frames + post_fault_frames must be <= capacity")
        if not self.vehicle_id or not self.vehicle_id.strip():
            raise ValueError("vehicle_id must be non-empty")


@dataclass(frozen=True)
class FlightFrame:
    """Immutable telemetry or event frame stored in the ring buffer."""

    seq: int
    timestamp_s: float
    channel: str
    payload: dict[str, Any] = field(default_factory=dict)
    fault_flag: bool = False

    def to_dict(self) -> dict[str, Any]:
        """Return a deep-copied dictionary representation of this frame."""
        return {
            "seq": self.seq,
            "timestamp_s": self.timestamp_s,
            "channel": self.channel,
            "payload": copy.deepcopy(self.payload),
            "fault_flag": self.fault_flag,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> FlightFrame:
        """Reconstruct a FlightFrame from a serialized mapping."""
        return cls(
            seq=int(data["seq"]),
            timestamp_s=float(data["timestamp_s"]),
            channel=str(data["channel"]),
            payload=copy.deepcopy(dict(data.get("payload", {}))),
            fault_flag=bool(data.get("fault_flag", False)),
        )


@dataclass(frozen=True)
class FaultMarker:
    """Latched fault trigger metadata and remaining post-fault quota."""

    trigger_seq: int | None
    trigger_timestamp_s: float
    reason: str
    post_remaining: int
