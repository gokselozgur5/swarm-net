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
