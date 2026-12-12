"""Blackbox flight recorder and deterministic JSONL replay."""

from collections.abc import Generator, Mapping
from dataclasses import dataclass, field
import json
import sys
from pathlib import Path
from typing import Any, Iterator, Optional

from swarm_net.models import DroneState, Vec3


@dataclass(frozen=True)
class ReplayFrame:
    """Single deterministic tick snapshot in a flight recording."""

    tick: int
    drones: dict[str, DroneState]
    events: list[dict[str, Any]] = field(default_factory=list)


def _equal_json(left: Any, right: Any) -> bool:
    if isinstance(left, dict):
        return (isinstance(right, dict) and left.keys() == right.keys()
                and all(_equal_json(value, right[key]) for key, value in left.items()))
    if isinstance(left, list):
        return (isinstance(right, list) and len(left) == len(right)
                and all(_equal_json(a, b) for a, b in zip(left, right)))
    return isinstance(left, bool) == isinstance(right, bool) and left == right


def _archive_scalar(value: Any, field: str, line_no: int | None = None) -> Any:
    if isinstance(value, (list, tuple)):
        seen = set()
        while isinstance(value, (list, tuple)) and len(value) == 1 and id(value) not in seen:
            seen.add(id(value))
            value = value[0]
    if field == "alive":
        if isinstance(value, bool):
            return value
    elif isinstance(value, (int, float)) and not isinstance(value, bool):
        if -sys.float_info.max <= value <= sys.float_info.max:
            return value
    where = "" if line_no is None else f" on line {line_no}"
    raise ValueError(f"invalid field {field}{where}")


def _validate_row_metadata(name: Any, task: Any, neighbors: Any, line_no: int | None) -> None:
    _require(name, str, "drone_id", line_no)
    if task is not None and not (
        isinstance(task, str)
        or (isinstance(task, int) and not isinstance(task, bool) and task in (0, 1))
    ):
        _require(task, str, "active_task_id", line_no)
    if line_no is not None or not isinstance(neighbors, (set, frozenset, tuple)):
        _require(neighbors, list, "neighbors", line_no)
    for neighbor in neighbors:
        _require(neighbor, str, "neighbors", line_no)


def _archive_position(point: Any) -> list[float]:
    seen = set()
    while isinstance(point, (list, tuple, set, frozenset)) and len(point) == 1:
        if id(point) in seen:
            break
        seen.add(id(point))
        point = next(iter(point))
    if isinstance(point, Vec3):
        point = (point.x, point.y, point.z)
    elif isinstance(point, Mapping):
        point = tuple(point.get(axis) for axis in "xyz")
    if not isinstance(point, (list, tuple)) or len(point) != 3:
        raise ValueError("invalid field position")
    return [_archive_scalar(value, f"position.{axis}") for axis, value in zip("xyz", point)]


_Observation = DroneState | list[DroneState] | tuple[DroneState]
_ObservationMap = Mapping[str, _Observation]


def _serialize_drone(drone: _Observation) -> dict[str, Any]:
    if isinstance(drone, (list, tuple)) and len(drone) == 1:
        drone = drone[0]
    if not isinstance(drone, DroneState):
        raise ValueError("invalid observation row")
    _validate_row_metadata(drone.drone_id, drone.active_task_id, drone.neighbors, None)
    vel = drone.velocity
    return {
        "drone_id": drone.drone_id,
        "position": _archive_position(drone.position),
        "battery": _archive_scalar(drone.battery, "battery"),
        "alive": _archive_scalar(drone.alive, "alive"),
        "last_heartbeat": _archive_scalar(drone.last_heartbeat, "last_heartbeat"),
        "active_task_id": drone.active_task_id,
        "neighbors": sorted(drone.neighbors),
        "velocity": [
            _archive_scalar(vel.x, "velocity.x"),
            _archive_scalar(vel.y, "velocity.y"),
            _archive_scalar(vel.z, "velocity.z"),
        ],
    }


def _require(value: Any, kind: type, name: str, line_no: int | None) -> None:
    if kind is int:
        valid = isinstance(value, int) and not isinstance(value, bool)
    else:
        valid = isinstance(value, kind)
    if not valid:
        where = "" if line_no is None else f" on line {line_no}"
        raise ValueError(f"invalid field {name}{where}")


def _validate_frame_fields(tick: Any, events: Any, line_no: int | None = None) -> None:
    _require(tick, int, "tick", line_no)
    _require(events, list, "events", line_no)
    for event in events:
        _require(event, dict, "events", line_no)


def _deserialize_drone(raw: dict[str, Any], line_no: int) -> DroneState:
    _require(raw, dict, "observation", line_no)
    neighbors = raw.get("neighbors", [])
    _validate_row_metadata(raw.get("drone_id"), raw.get("active_task_id"), neighbors, line_no)
    pos = raw.get("position")
    if not isinstance(pos, list) or len(pos) != 3:
        raise ValueError(f"invalid field position on line {line_no}")
    pos = [_archive_scalar(value, f"position.{axis}", line_no) for axis, value in zip("xyz", pos)]
    if "velocity" not in raw:
        velocity = Vec3(0.0, 0.0, 0.0)
    else:
        vel = raw["velocity"]
        if not isinstance(vel, list) or len(vel) != 3:
            raise ValueError(f"invalid field velocity on line {line_no}")
        vel = [_archive_scalar(value, f"velocity.{axis}", line_no) for axis, value in zip("xyz", vel)]
        velocity = Vec3(float(vel[0]), float(vel[1]), float(vel[2]))
    return DroneState(
        drone_id=raw["drone_id"],
        position=Vec3(float(pos[0]), float(pos[1]), float(pos[2])),
        battery=float(_archive_scalar(raw.get("battery"), "battery", line_no)),
        alive=_archive_scalar(raw.get("alive"), "alive", line_no),
        last_heartbeat=float(_archive_scalar(raw.get("last_heartbeat"), "last_heartbeat", line_no)),
        active_task_id=raw.get("active_task_id"),
        neighbors=set(neighbors),
        velocity=velocity,
    )


def _separate_complete_record(path: Path) -> None:
    """Keep a prior record on its own line before the next frame."""
    if not path.is_file():
        return
    with path.open("rb") as stream:
        end = stream.seek(0, 2)
        if end == 0:
            return
        stream.seek(-1, 2)
        if stream.read(1) == b"\n":
            return
        cursor = end
        while cursor:
            start = max(0, cursor - 8192)
            stream.seek(start)
            newline = stream.read(cursor - start).rfind(b"\n")
            if newline >= 0:
                cursor = start + newline + 1
                break
            cursor = start
        stream.seek(cursor)
        tail = stream.read(end - cursor)
    try:
        json.loads(tail)
    except json.JSONDecodeError as exc:
        raise ValueError(
            "incomplete final JSON record requires recovery"
        ) from exc
    with path.open("ab") as handle:
        handle.write(b"\n")


class FlightRecorder:
    """Append-only JSONL blackbox flight recorder."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        _separate_complete_record(self.path)
        self._fp = self.path.open("a", encoding="utf-8")

    def record(
        self,
        tick: int,
        drones: _ObservationMap | list[_ObservationMap] | tuple[_ObservationMap],
        events: Optional[list[dict[str, Any]]] = None,
    ) -> None:
        """Write one deterministic tick snapshot as a JSONL line."""
        events = [] if events is None else events
        _validate_frame_fields(tick, events)
        if isinstance(drones, (list, tuple)) and len(drones) == 1:
            drones = drones[0]
        if not isinstance(drones, Mapping):
            raise ValueError("invalid observation mapping")
        payload = {
            "tick": tick,
            "drones": {
                did: _serialize_drone(drones[did]) for did in sorted(drones)
            },
            "events": events,
        }
        self._fp.write(json.dumps(payload, sort_keys=True, allow_nan=False) + "\n")

    def flush(self) -> None:
        """Flush buffered frames to disk."""
        self._fp.flush()

    def close(self) -> None:
        """Flush and close the underlying JSONL file."""
        if not self._fp.closed:
            self._fp.flush()
            self._fp.close()

    def __enter__(self) -> "FlightRecorder":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()


class FlightReplayer:
    """Deterministic JSONL flight log reader and comparator."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)

    def frames(self) -> Generator[ReplayFrame, None, None]:
        """Yield ReplayFrame objects in recorded tick order."""
        with self.path.open("r", encoding="utf-8") as fp:
            for line_no, line in enumerate(fp, start=1):
                stripped = line.strip()
                if not stripped:
                    continue
                raw = json.loads(stripped)
                events = raw.get("events", [])
                _validate_frame_fields(raw["tick"], events, line_no)
                drones = {
                    did: _deserialize_drone(d, line_no)
                    for did, d in raw["drones"].items()
                }
                yield ReplayFrame(
                    tick=raw["tick"],
                    drones=drones,
                    events=list(events),
                )

    def load(self) -> list[ReplayFrame]:
        """Load all frames into memory."""
        return list(self.frames())

    def seek(self, tick: int) -> Optional[ReplayFrame]:
        """Return the first frame matching the requested tick, or None."""
        for frame in self.frames():
            if frame.tick == tick:
                return frame
        return None

    def matches(self, other_path: str | Path) -> bool:
        """Return True if another recording has identical frame sequence."""
        end = object()
        left = self.frames()
        right = FlightReplayer(other_path).frames()

        def marked(stream: Iterator[ReplayFrame]) -> Iterator[object]:
            yield from stream
            yield end

        try:
            for ours, theirs in zip(marked(left), marked(right)):
                if ours is end and theirs is end:
                    return True
                if ours is end or theirs is end:
                    return False
                if not isinstance(ours, ReplayFrame) or not isinstance(theirs, ReplayFrame):
                    return False
                if (ours.tick != theirs.tick or ours.drones != theirs.drones
                        or not _equal_json(ours.events, theirs.events)):
                    return False
        finally:
            left.close()
            right.close()
        return False
