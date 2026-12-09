"""P2P mesh transport adapter bridging swarm-net to ghostmesh wire format."""

from dataclasses import dataclass
import json
import struct
from typing import Any, Dict, Optional
import zlib

from swarm_net.models import DroneState, Task, Vec3

GHOSTMESH_MAGIC = b"GM01"
PROTOCOL_VERSION = 1
FRAME_BEACON = "beacon"
FRAME_TASK = "task"
_HEADER_STRUCT = struct.Struct(">4sBBIIH")
_KIND_BY_TYPE = {FRAME_BEACON: 1, FRAME_TASK: 3}
_TYPE_BY_KIND = {1: FRAME_BEACON, 3: FRAME_TASK}


def _node_id_to_u32(node_id: str) -> int:
    """Map a string node identifier deterministically to a u32 sender id."""
    if node_id.isdigit():
        numeric = int(node_id)
        if 0 <= numeric <= 0xFFFFFFFF:
            return numeric
    return zlib.crc32(node_id.encode("utf-8")) & 0xFFFFFFFF


@dataclass(frozen=True)
class GhostBeacon:
    """Compact ghostmesh peer-discovery beacon frame."""

    node_id: str
    pos: tuple[float, float, float]
    battery: float
    alive: bool
    seq: int
    neighbors: tuple[str, ...] = ()


@dataclass(frozen=True)
class GhostTaskFrame:
    """Compact ghostmesh task-allocation wire frame."""

    task_id: str
    target: tuple[float, float, float]
    priority: int
    assigned_to: Optional[str] = None
    completed: bool = False


def encode_wire_frame(
    frame_type: str,
    payload: Dict[str, Any],
    *,
    sender_id: int = 0,
    seq: int = 0,
) -> bytes:
    """Serialize a typed ghostmesh frame with the 16-byte GM01 binary header."""
    kind = _KIND_BY_TYPE.get(frame_type)
    if kind is None:
        raise ValueError(f"Unsupported ghostmesh frame type: {frame_type!r}")
    body = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    if len(body) > 0xFFFF:
        raise ValueError("Ghostmesh payload exceeds u16 length limit")
    header = _HEADER_STRUCT.pack(
        GHOSTMESH_MAGIC,
        PROTOCOL_VERSION,
        kind,
        sender_id & 0xFFFFFFFF,
        seq & 0xFFFFFFFF,
        len(body),
    )
    return header + body


def decode_wire_frame(raw: bytes) -> tuple[str, Dict[str, Any]]:
    """Deserialize and validate a GM01 binary-framed ghostmesh wire frame."""
    if len(raw) < _HEADER_STRUCT.size:
        raise ValueError("Truncated ghostmesh wire frame")
    magic, version, kind, sender_id, seq, payload_len = _HEADER_STRUCT.unpack_from(raw, 0)
    if magic != GHOSTMESH_MAGIC:
        raise ValueError(f"Invalid ghostmesh magic: {magic!r}")
    if version != PROTOCOL_VERSION:
        raise ValueError(f"Unsupported ghostmesh version: {version}")
    frame_type = _TYPE_BY_KIND.get(kind)
    if frame_type is None:
        raise ValueError(f"Unsupported ghostmesh frame kind: {kind}")
    if len(raw) != _HEADER_STRUCT.size + payload_len:
        raise ValueError("Ghostmesh frame length mismatch")
    body = raw[_HEADER_STRUCT.size :]
    if not body:
        return frame_type, {
            "node_id": str(sender_id),
            "pos": [0.0, 0.0, 0.0],
            "battery": 0.0,
            "alive": True,
            "seq": seq,
            "neighbors": [],
        }
    data = json.loads(body.decode("utf-8"))
    if not isinstance(data, dict):
        raise ValueError("Ghostmesh frame payload must be a JSON object")
    return frame_type, data


class GhostMeshAdapter:
    """Bridges swarm-net DroneState and Task models to ghostmesh wire frames."""

    def __init__(self) -> None:
        self._seq: Dict[str, int] = {}

    def encode_drone_state(self, drone: DroneState) -> bytes:
        """Encode a DroneState into a ghostmesh beacon wire frame."""
        seq = self._seq.get(drone.drone_id, 0) + 1
        self._seq[drone.drone_id] = seq
        payload: Dict[str, Any] = {
            "node_id": drone.drone_id,
            "pos": [round(drone.position.x, 3), round(drone.position.y, 3), round(drone.position.z, 3)],
            "battery": round(drone.battery, 2),
            "alive": drone.alive,
            "seq": seq,
            "neighbors": sorted(drone.neighbors),
        }
        return encode_wire_frame(
            FRAME_BEACON,
            payload,
            sender_id=_node_id_to_u32(drone.drone_id),
            seq=seq,
        )

    def decode_beacon(self, raw: bytes) -> GhostBeacon:
        """Decode raw wire bytes into a GhostBeacon dataclass."""
        frame_type, data = decode_wire_frame(raw)
        if frame_type != FRAME_BEACON:
            raise ValueError(f"Expected beacon frame, got {frame_type!r}")
        pos = data["pos"]
        return GhostBeacon(
            node_id=str(data["node_id"]),
            pos=(float(pos[0]), float(pos[1]), float(pos[2])),
            battery=float(data["battery"]),
            alive=bool(data["alive"]),
            seq=int(data["seq"]),
            neighbors=tuple(str(n) for n in data.get("neighbors", [])),
        )


    def encode_task(self, task: Task) -> bytes:
        """Encode a Task into a ghostmesh task wire frame."""
        payload: Dict[str, Any] = {
            "task_id": task.task_id,
            "target": [round(task.target.x, 3), round(task.target.y, 3), round(task.target.z, 3)],
            "priority": task.priority,
            "assigned_to": task.assigned_to,
            "completed": task.completed,
        }
        return encode_wire_frame(FRAME_TASK, payload)

    def decode_task(self, raw: bytes) -> GhostTaskFrame:
        """Decode raw wire bytes into a GhostTaskFrame dataclass."""
        frame_type, data = decode_wire_frame(raw)
        if frame_type != FRAME_TASK:
            raise ValueError(f"Expected task frame, got {frame_type!r}")
        target = data["target"]
        return GhostTaskFrame(
            task_id=str(data["task_id"]),
            target=(float(target[0]), float(target[1]), float(target[2])),
            priority=int(data["priority"]),
            assigned_to=data.get("assigned_to"),
            completed=bool(data.get("completed", False)),
        )
