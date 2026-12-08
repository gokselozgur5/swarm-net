"""Fixed-capacity blackbox flight recorder with freeze-on-fault dump."""

from __future__ import annotations

import copy
from dataclasses import dataclass, field, replace
from enum import Enum
import hashlib
import json
import math
from typing import Any


def _integer_count(name: str, value: object) -> int:
    """Accept an int or an integral float. Reject bools and fractions by name."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be an integer count")
    if isinstance(value, float):
        if not math.isfinite(value) or not value.is_integer():
            raise ValueError(f"{name} must be an integer count")
        return int(value)
    return value


class RecorderState(str, Enum):
    """Lifecycle state of the blackbox flight recorder."""

    ARMED = "armed"
    POST_CAPTURE = "post_capture"
    FROZEN = "frozen"


@dataclass(frozen=True)
class FlightRecorderConfig:
    """Capacity and pre/post-fault window limits for FlightRecorder.

    pre_fault_frames counts records at or before the trigger. Zero leaves the
    marked frame out of the default window. dump(window_only=False) returns
    all retained frames. Both export modes set marked_frame_excluded when
    the resulting archive omits the latched trigger frame.

    Counts are integers. An integral float from a configuration loader is
    stored as int. Booleans and fractional values name the invalid option.
    """

    capacity: int
    pre_fault_frames: int
    post_fault_frames: int = 0
    vehicle_id: str = "swarm-node"

    def __post_init__(self) -> None:
        capacity = _integer_count("capacity", self.capacity)
        pre_fault_frames = _integer_count("pre_fault_frames", self.pre_fault_frames)
        post_fault_frames = _integer_count("post_fault_frames", self.post_fault_frames)
        object.__setattr__(self, "capacity", capacity)
        object.__setattr__(self, "pre_fault_frames", pre_fault_frames)
        object.__setattr__(self, "post_fault_frames", post_fault_frames)
        if capacity < 1:
            raise ValueError("capacity must be >= 1")
        if pre_fault_frames < 0 or post_fault_frames < 0:
            raise ValueError("pre_fault_frames and post_fault_frames must be >= 0")
        if pre_fault_frames + post_fault_frames > capacity:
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

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", float(self.timestamp_s))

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


def _require_string_mapping_keys(value: Any) -> None:
    """Reject non-string keys and keys that share one normalized name."""
    if isinstance(value, dict):
        seen: set[str] = set()
        for key, item in value.items():
            if isinstance(key, str):
                name = key
            elif str(key) in seen or str(key) in value:
                raise ValueError("ambiguous mapping keys")
            else:
                raise ValueError("mapping keys must be strings")
            if name in seen:
                raise ValueError("ambiguous mapping keys")
            seen.add(name)
            _require_string_mapping_keys(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            _require_string_mapping_keys(item)


def _validate_strict_json_payload(payload: dict[str, Any]) -> None:
    """Reject payloads that cannot be encoded with strict JSON (no NaN/Inf)."""
    _require_string_mapping_keys(payload)
    try:
        json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise ValueError("payload contains values outside the strict JSON domain") from exc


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
    """Checksummed blackbox export snapshot with fault metadata.

    trigger_timestamp_s is the latched incident time. None means the archive
    omitted that field, as older exports did, or the recording has no trigger.
    marked_frame_excluded is true only when a latched trigger sequence is
    absent from this dump. Retrieve it with dump(window_only=False) while the
    ring still holds it. An untriggered recording leaves the flag false.
    """

    vehicle_id: str
    state: RecorderState
    capacity: int
    dropped_frames: int
    trigger_seq: int | None
    fault_reason: str | None
    frames: tuple[FlightFrame, ...]
    checksum_sha256: str = ""
    trigger_timestamp_s: float | None = None
    marked_frame_excluded: bool = False

    def body_dict(self) -> dict[str, Any]:
        """Return dump fields covered by the SHA-256 integrity digest."""
        body: dict[str, Any] = {
            "vehicle_id": self.vehicle_id,
            "state": self.state.value,
            "capacity": self.capacity,
            "dropped_frames": self.dropped_frames,
            "trigger_seq": self.trigger_seq,
            "fault_reason": self.fault_reason,
            "frames": [frame.to_dict() for frame in self.frames],
        }
        if self.trigger_timestamp_s is not None:
            body["trigger_timestamp_s"] = self.trigger_timestamp_s
        if self.marked_frame_excluded:
            body["marked_frame_excluded"] = True
        return body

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
        body = {
            key: data[key]
            for key in (
                "vehicle_id",
                "state",
                "capacity",
                "dropped_frames",
                "trigger_seq",
                "fault_reason",
                "frames",
            )
        }
        if "trigger_timestamp_s" in data:
            body["trigger_timestamp_s"] = data["trigger_timestamp_s"]
        if data.get("marked_frame_excluded"):
            body["marked_frame_excluded"] = True
        checksum = str(data.get("checksum_sha256", ""))
        if verify and checksum != compute_dump_checksum(body):
            raise ValueError("flight dump checksum mismatch")
        raw_mark = data["trigger_timestamp_s"] if "trigger_timestamp_s" in data else None
        mark = None if raw_mark is None else float(raw_mark)
        dump = cls(
            vehicle_id=str(data["vehicle_id"]),
            state=RecorderState(str(data["state"])),
            capacity=int(data["capacity"]),
            dropped_frames=int(data["dropped_frames"]),
            trigger_seq=data["trigger_seq"],
            fault_reason=data["fault_reason"],
            frames=tuple(FlightFrame.from_dict(item) for item in data["frames"]),
            trigger_timestamp_s=mark,
            marked_frame_excluded=bool(data.get("marked_frame_excluded", False)),
            checksum_sha256=checksum,
        )
        if verify:
            normalized = compute_dump_checksum(dump.body_dict())
            if normalized != checksum:
                dump = replace(dump, checksum_sha256=normalized)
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

    def _chronological(self) -> list[FlightFrame]:
        start = (self._write_idx - self._count) % self.config.capacity
        ordered: list[FlightFrame] = []
        for offset in range(self._count):
            slot = self._slots[(start + offset) % self.config.capacity]
            if slot is not None:
                ordered.append(slot)
        return ordered

    def snapshot(self) -> tuple[FlightFrame, ...]:
        """Return currently buffered frames in chronological order."""
        return tuple(copy.deepcopy(slot) for slot in self._chronological())

    def _checked_fault_reason(self, reason: str) -> str:
        if not reason or not reason.strip():
            raise ValueError("reason must be non-empty")
        return reason

    def trigger_fault(self, reason: str, *, timestamp_s: float | None = None) -> FaultMarker:
        """Latch fault trigger and enter post-fault capture or frozen state.

        A timestamp equal to the last frame is the incident boundary.
        An earlier manual timestamp is an incompatible chronology.
        A later frame at the marker time is post-fault; a strictly earlier one is not.
        """
        if self._state != RecorderState.ARMED:
            raise RuntimeError("recorder already triggered or frozen")
        reason = self._checked_fault_reason(reason)
        ts = (self._last_timestamp_s if self._last_timestamp_s is not None else 0.0) if timestamp_s is None else timestamp_s
        if not math.isfinite(ts):
            raise ValueError("timestamp_s must be finite")
        if self._last_timestamp_s is not None and ts < self._last_timestamp_s:
            raise ValueError("incompatible chronology")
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
        """Record one frame unless frozen; return None when already frozen.

        Payload values must be strict-JSON-serializable; use ``None`` for a missing reading.
        """
        if self._state == RecorderState.FROZEN:
            return None
        if not math.isfinite(timestamp_s):
            raise ValueError("timestamp_s must be finite")
        if self._last_timestamp_s is not None and timestamp_s < self._last_timestamp_s:
            raise ValueError("timestamp_s must be monotonic")
        if not channel or not channel.strip():
            raise ValueError("channel must be non-empty")
        data = copy.deepcopy(payload) if payload is not None else {}
        _validate_strict_json_payload(data)
        if self._state == RecorderState.ARMED and fault_flag:
            fault_reason = self._checked_fault_reason(fault_reason or "frame_fault")
        if (
            self._state == RecorderState.POST_CAPTURE
            and self._fault is not None
            and timestamp_s < self._fault.trigger_timestamp_s
        ):
            raise ValueError("incompatible chronology")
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

    def export_window(self) -> tuple[FlightFrame, ...]:
        """Export chronological pre/post-fault window around the latched trigger."""
        frames = self._chronological()
        if self._fault is None:
            chosen = frames
        else:
            t_seq = self._fault.trigger_seq
            if t_seq is None:
                limit = self.config.post_fault_frames
                chosen = frames[:limit] if limit > 0 else []
            else:
                pre = [f for f in frames if f.seq <= t_seq]
                post = [f for f in frames if f.seq > t_seq]
                pre_slice = pre[-self.config.pre_fault_frames :] if self.config.pre_fault_frames > 0 else []
                post_slice = post[: self.config.post_fault_frames] if self.config.post_fault_frames > 0 else []
                chosen = pre_slice + post_slice
        return tuple(copy.deepcopy(frame) for frame in chosen)

    def _unsigned_dump(self, *, window_only: bool) -> FlightDump:
        frames = self.export_window() if window_only else self.snapshot()
        trigger_seq = self._fault.trigger_seq if self._fault else None
        fault_reason = self._fault.reason if self._fault else None
        trigger_timestamp_s = self._fault.trigger_timestamp_s if self._fault else None
        marked_frame_excluded = trigger_seq is not None and (
            not frames or trigger_seq < frames[0].seq or trigger_seq > frames[-1].seq
        )
        return FlightDump(
            vehicle_id=self.config.vehicle_id,
            state=self._state,
            capacity=self.config.capacity,
            dropped_frames=self._dropped_frames,
            trigger_seq=trigger_seq,
            fault_reason=fault_reason,
            frames=frames,
            trigger_timestamp_s=trigger_timestamp_s,
            marked_frame_excluded=marked_frame_excluded,
        )

    def dump(self, *, window_only: bool = True) -> FlightDump:
        """Build a SHA-256 checksummed FlightDump from the current buffer."""
        unsigned = self._unsigned_dump(window_only=window_only)
        return replace(unsigned, checksum_sha256=compute_dump_checksum(unsigned.body_dict()))

    def dump_json(self, *, window_only: bool = True) -> str:
        """Serialize a checksummed FlightDump to canonical JSON text."""
        body = self._unsigned_dump(window_only=window_only).body_dict()
        body["checksum_sha256"] = compute_dump_checksum(body)
        return json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False)
