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
