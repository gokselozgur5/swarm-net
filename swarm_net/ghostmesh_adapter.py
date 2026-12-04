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
