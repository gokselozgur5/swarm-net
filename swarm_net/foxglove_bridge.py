"""Foxglove / rosbridge WebSocket JSON topic publisher for swarm telemetry."""

from dataclasses import dataclass
import json
from typing import Any, Iterable, Optional

from swarm_net.jamming import JamZone
from swarm_net.models import DroneState, Task
from swarm_net.telemetry import TelemetrySnapshot


@dataclass(frozen=True)
class FoxgloveTopicConfig:
    """Topic names and frame ID for Foxglove / rosbridge publishing."""

    frame_id: str = "map"
    poses_topic: str = "/swarm/poses"
    tasks_topic: str = "/swarm/tasks"
    jam_zones_topic: str = "/swarm/jam_zones"
    telemetry_topic: str = "/swarm/telemetry"


def rosbridge_advertise(topic: str, msg_type: str) -> dict[str, Any]:
    """Build a rosbridge v2 advertise operation payload."""
    return {"op": "advertise", "topic": topic, "type": msg_type}


def rosbridge_publish(topic: str, msg: dict[str, Any]) -> dict[str, Any]:
    """Build a rosbridge v2 publish operation payload."""
    return {"op": "publish", "topic": topic, "msg": msg}


def serialize_drone_poses(
    drones: Iterable[DroneState],
    frame_id: str = "map",
) -> dict[str, Any]:
    """Serialize drone states into a PoseArray-compatible JSON payload."""
    poses = [
        {
            "drone_id": d.drone_id,
            "alive": d.alive,
            "battery": round(d.battery, 2),
            "active_task_id": d.active_task_id,
            "position": {"x": d.position.x, "y": d.position.y, "z": d.position.z},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        }
        for d in drones
    ]
    return {"header": {"frame_id": frame_id}, "poses": poses}


def serialize_tasks(
    tasks: Iterable[Task],
    frame_id: str = "map",
) -> dict[str, Any]:
    """Serialize mission tasks into a Foxglove-friendly marker list payload."""
    items = [
        {
            "task_id": t.task_id,
            "priority": t.priority,
            "assigned_to": t.assigned_to,
            "completed": t.completed,
            "target": {"x": t.target.x, "y": t.target.y, "z": t.target.z},
        }
        for t in tasks
    ]
    return {"header": {"frame_id": frame_id}, "tasks": items}
