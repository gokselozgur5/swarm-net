"""P2P mesh transport adapter bridging swarm-net to ghostmesh wire format."""

from dataclasses import dataclass
import json
from typing import Any, Dict, List, Optional

from swarm_net.models import DroneState, Task, Vec3

GHOSTMESH_MAGIC = "GM1"
FRAME_BEACON = "beacon"
FRAME_TASK = "task"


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


def encode_wire_frame(frame_type: str, payload: Dict[str, Any]) -> bytes:
    """Serialize a typed ghostmesh frame into compact UTF-8 JSON bytes."""
    envelope = {"magic": GHOSTMESH_MAGIC, "type": frame_type, "data": payload}
    return json.dumps(envelope, separators=(",", ":")).encode("utf-8")


def decode_wire_frame(raw: bytes) -> tuple[str, Dict[str, Any]]:
    """Deserialize and validate a ghostmesh wire frame."""
    envelope = json.loads(raw.decode("utf-8"))
    if envelope.get("magic") != GHOSTMESH_MAGIC:
        raise ValueError(f"Invalid ghostmesh magic: {envelope.get('magic')!r}")
    frame_type = envelope.get("type")
    if frame_type not in (FRAME_BEACON, FRAME_TASK):
        raise ValueError(f"Unsupported ghostmesh frame type: {frame_type!r}")
    data = envelope.get("data")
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
        return encode_wire_frame(FRAME_BEACON, payload)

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
