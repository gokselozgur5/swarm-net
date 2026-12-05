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


def compute_dump_checksum(payload: dict[str, Any]) -> str:
    """Compute canonical SHA-256 checksum for a flight dump body."""
    canonical = json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    )
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


@dataclass(frozen=True)
class FlightDump:
    """Checksummed blackbox export snapshot with fault metadata."""

    vehicle_id: str
    state: RecorderState
    capacity: int
    dropped_frames: int
    trigger_seq: int | None
    fault_reason: str | None
    frames: tuple[FlightFrame, ...]
    checksum_sha256: str = ""

    def body_dict(self) -> dict[str, Any]:
        """Return dump fields covered by the SHA-256 integrity digest."""
        return {
            "vehicle_id": self.vehicle_id,
            "state": self.state.value,
            "capacity": self.capacity,
            "dropped_frames": self.dropped_frames,
            "trigger_seq": self.trigger_seq,
            "fault_reason": self.fault_reason,
            "frames": [frame.to_dict() for frame in self.frames],
        }

    def verify_checksum(self) -> bool:
        """Return True if checksum_sha256 matches the canonical dump body."""
        return self.checksum_sha256 == compute_dump_checksum(self.body_dict())

    def to_dict(self) -> dict[str, Any]:
        """Return full dictionary payload including checksum_sha256."""
        data = self.body_dict()
        data["checksum_sha256"] = self.checksum_sha256
        return data

    def to_json(self) -> str:
        """Serialize this checksummed dump to canonical JSON text."""
        return json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":"), allow_nan=False)

    @classmethod
    def from_json(cls, raw: str, *, verify: bool = True) -> FlightDump:
        """Deserialize a FlightDump from JSON and optionally verify checksum."""
        data = json.loads(raw)
        dump = cls(
            vehicle_id=str(data["vehicle_id"]),
            state=RecorderState(str(data["state"])),
            capacity=int(data["capacity"]),
            dropped_frames=int(data["dropped_frames"]),
            trigger_seq=data["trigger_seq"],
            fault_reason=data["fault_reason"],
            frames=tuple(FlightFrame.from_dict(item) for item in data["frames"]),
            checksum_sha256=str(data.get("checksum_sha256", "")),
        )
        if verify and not dump.verify_checksum():
            raise ValueError("flight dump checksum mismatch")
        return dump


class FlightRecorder:
    """Fixed-capacity ring-buffer blackbox with freeze-on-fault export."""

    def __init__(self, config: FlightRecorderConfig) -> None:
        self.config = config
        self.reset()

    def reset(self) -> None:
        """Clear all recorded frames and re-arm the blackbox recorder."""
        self._slots: list[FlightFrame | None] = [None] * self.config.capacity
        self._write_idx = 0
        self._count = 0
        self._next_seq = 0
        self._dropped_frames = 0
        self._last_timestamp_s: float | None = None
        self._state = RecorderState.ARMED
        self._fault: FaultMarker | None = None

    @property
    def state(self) -> RecorderState:
        return self._state

    @property
    def count(self) -> int:
        return self._count

    @property
    def dropped_frames(self) -> int:
        return self._dropped_frames

    @property
    def fault_marker(self) -> FaultMarker | None:
        return self._fault

    def _push_frame(self, frame: FlightFrame) -> None:
        if self._count == self.config.capacity:
            self._dropped_frames += 1
        else:
            self._count += 1
        self._slots[self._write_idx] = frame
        self._write_idx = (self._write_idx + 1) % self.config.capacity

    def snapshot(self) -> tuple[FlightFrame, ...]:
        """Return currently buffered frames in chronological order."""
        start = (self._write_idx - self._count) % self.config.capacity
        ordered: list[FlightFrame] = []
        for offset in range(self._count):
            slot = self._slots[(start + offset) % self.config.capacity]
            if slot is not None:
                ordered.append(copy.deepcopy(slot))
        return tuple(ordered)

    def trigger_fault(self, reason: str, *, timestamp_s: float | None = None) -> FaultMarker:
        """Latch fault trigger and enter post-fault capture or frozen state."""
        if self._state != RecorderState.ARMED:
            raise RuntimeError("recorder already triggered or frozen")
        if not reason or not reason.strip():
            raise ValueError("reason must be non-empty")
        ts = (self._last_timestamp_s if self._last_timestamp_s is not None else 0.0) if timestamp_s is None else timestamp_s
        if not math.isfinite(ts):
            raise ValueError("timestamp_s must be finite")
        trigger_seq = self._next_seq - 1 if self._next_seq > 0 else None
        post_rem = self.config.post_fault_frames
        self._fault = FaultMarker(trigger_seq, ts, reason, post_rem)
        self._state = RecorderState.FROZEN if post_rem == 0 else RecorderState.POST_CAPTURE
        return self._fault

    def record(
        self,
        timestamp_s: float,
        channel: str,
        payload: dict[str, Any] | None = None,
        *,
        fault_flag: bool = False,
        fault_reason: str | None = None,
    ) -> FlightFrame | None:
        """Record one frame unless frozen; return None when already frozen."""
        if not math.isfinite(timestamp_s):
            raise ValueError("timestamp_s must be finite")
        if self._last_timestamp_s is not None and timestamp_s < self._last_timestamp_s:
            raise ValueError("timestamp_s must be monotonic")
        if not channel or not channel.strip():
            raise ValueError("channel must be non-empty")
        if self._state == RecorderState.FROZEN:
            return None
        data = copy.deepcopy(payload) if payload is not None else {}
        frame = FlightFrame(self._next_seq, timestamp_s, channel, data, fault_flag)
        self._next_seq += 1
        self._last_timestamp_s = timestamp_s
        self._push_frame(frame)
        if self._state == RecorderState.ARMED and fault_flag:
            self.trigger_fault(fault_reason or "frame_fault", timestamp_s=timestamp_s)
        elif self._state == RecorderState.POST_CAPTURE and self._fault is not None:
            rem = max(0, self._fault.post_remaining - 1)
            self._fault = FaultMarker(self._fault.trigger_seq, self._fault.trigger_timestamp_s, self._fault.reason, rem)
            if rem == 0:
                self._state = RecorderState.FROZEN
        return copy.deepcopy(frame)
