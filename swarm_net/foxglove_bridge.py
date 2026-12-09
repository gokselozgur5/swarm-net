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
    """Serialize drone states into a geometry_msgs/PoseArray payload."""
    poses = [
        {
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
    """Serialize mission tasks into a visualization_msgs/MarkerArray payload."""
    markers = [
        {
            "header": {"frame_id": frame_id},
            "ns": "tasks",
            "id": idx,
            "type": 2,
            "action": 0,
            "pose": {
                "position": {"x": t.target.x, "y": t.target.y, "z": t.target.z},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            },
            "scale": {"x": 1.0, "y": 1.0, "z": 1.0},
            "text": t.task_id,
        }
        for idx, t in enumerate(tasks)
    ]
    return {"markers": markers}


def serialize_jam_zones(
    zones: Iterable[JamZone],
    frame_id: str = "map",
) -> dict[str, Any]:
    """Serialize spherical RF jamming zones into a visualization_msgs/MarkerArray payload."""
    markers = [
        {
            "header": {"frame_id": frame_id},
            "ns": "jam_zones",
            "id": idx,
            "type": 2,
            "action": 0,
            "pose": {
                "position": {"x": z.center.x, "y": z.center.y, "z": z.center.z},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            },
            "scale": {"x": z.radius * 2.0, "y": z.radius * 2.0, "z": z.radius * 2.0},
            "text": z.zone_id,
        }
        for idx, z in enumerate(zones)
    ]
    return {"markers": markers}


def serialize_telemetry(snapshot: TelemetrySnapshot) -> dict[str, Any]:
    """Serialize a TelemetrySnapshot into a flat JSON-ready dictionary."""
    return {
        "sim_time": snapshot.sim_time,
        "total_drones": snapshot.total_drones,
        "alive_drones": snapshot.alive_drones,
        "dead_drones": snapshot.dead_drones,
        "total_tasks": snapshot.total_tasks,
        "completed_tasks": snapshot.completed_tasks,
        "completion_rate": snapshot.completion_rate,
        "avg_battery": snapshot.avg_battery,
        "mesh_connectivity_ratio": snapshot.mesh_connectivity_ratio,
    }


class FoxgloveBridge:
    """Stateless rosbridge / Foxglove WebSocket JSON topic publisher."""

    def __init__(self, config: Optional[FoxgloveTopicConfig] = None) -> None:
        self.config = config or FoxgloveTopicConfig()

    def advertise_all(self) -> list[dict[str, Any]]:
        """Return rosbridge advertise messages for all configured topics."""
        c = self.config
        return [
            rosbridge_advertise(c.poses_topic, "geometry_msgs/PoseArray"),
            rosbridge_advertise(c.tasks_topic, "visualization_msgs/MarkerArray"),
            rosbridge_advertise(c.jam_zones_topic, "visualization_msgs/MarkerArray"),
            rosbridge_advertise(c.telemetry_topic, "std_msgs/String"),
        ]

    def publish_frame(
        self,
        drones: Iterable[DroneState],
        tasks: Iterable[Task] = (),
        jam_zones: Iterable[JamZone] = (),
        telemetry: Optional[TelemetrySnapshot] = None,
    ) -> list[dict[str, Any]]:
        """Build rosbridge publish payloads for a single simulation frame."""
        c = self.config
        msgs = [
            rosbridge_publish(c.poses_topic, serialize_drone_poses(drones, c.frame_id)),
            rosbridge_publish(c.tasks_topic, serialize_tasks(tasks, c.frame_id)),
            rosbridge_publish(c.jam_zones_topic, serialize_jam_zones(jam_zones, c.frame_id)),
        ]
        if telemetry is not None:
            payload = {"data": json.dumps(serialize_telemetry(telemetry))}
            msgs.append(rosbridge_publish(c.telemetry_topic, payload))
        return msgs

    def to_json_lines(
        self,
        drones: Iterable[DroneState],
        tasks: Iterable[Task] = (),
        jam_zones: Iterable[JamZone] = (),
        telemetry: Optional[TelemetrySnapshot] = None,
    ) -> list[str]:
        """Serialize a simulation frame into WebSocket-ready JSON strings."""
        return [json.dumps(m) for m in self.publish_frame(drones, tasks, jam_zones, telemetry)]
