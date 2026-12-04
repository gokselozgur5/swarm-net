"""Blackbox flight recorder and deterministic JSONL replay."""

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any, Iterator, Optional

from swarm_net.models import DroneState, Vec3


@dataclass(frozen=True)
class ReplayFrame:
    """Single deterministic tick snapshot in a flight recording."""

    tick: int
    drones: dict[str, DroneState]
    events: list[dict[str, Any]] = field(default_factory=list)


def _serialize_drone(drone: DroneState) -> dict[str, Any]:
    return {
        "drone_id": drone.drone_id,
        "position": [drone.position.x, drone.position.y, drone.position.z],
        "battery": drone.battery,
        "alive": drone.alive,
        "last_heartbeat": drone.last_heartbeat,
        "active_task_id": drone.active_task_id,
        "neighbors": sorted(drone.neighbors),
    }


def _deserialize_drone(raw: dict[str, Any]) -> DroneState:
    pos = raw["position"]
    return DroneState(
        drone_id=raw["drone_id"],
        position=Vec3(float(pos[0]), float(pos[1]), float(pos[2])),
        battery=float(raw["battery"]),
        alive=bool(raw["alive"]),
        last_heartbeat=float(raw["last_heartbeat"]),
        active_task_id=raw.get("active_task_id"),
        neighbors=set(raw.get("neighbors", [])),
    )
