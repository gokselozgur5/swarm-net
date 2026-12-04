"""Natural language to validated MissionPlan JSON schema planner."""

from dataclasses import dataclass, field
import json
import re
from typing import Any, Optional
from urllib import error as urlerror, request as urlrequest

MAX_DRONES = 100
MAX_ALTITUDE_M = 500.0
MAX_COORD_M = 10000.0
VALID_FORMATIONS = frozenset({"grid", "line", "circle", "v_formation"})


@dataclass(frozen=True)
class WaypointPlan:
    """Validated mission waypoint target."""

    task_id: str
    x: float
    y: float
    z: float
    priority: int = 1


@dataclass(frozen=True)
class MissionPlan:
    """Validated swarm mission plan schema."""

    mission_name: str
    drone_count: int
    formation: str
    waypoints: tuple[WaypointPlan, ...] = field(default_factory=tuple)

    def to_dict(self) -> dict[str, Any]:
        """Serialize mission plan to JSON-compatible dictionary."""
        return {
            "mission_name": self.mission_name,
            "drone_count": self.drone_count,
            "formation": self.formation,
            "waypoints": [
                {"task_id": w.task_id, "x": w.x, "y": w.y, "z": w.z, "priority": w.priority}
                for w in self.waypoints
            ],
        }
