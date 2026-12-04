"""ADS-B / RemoteID intruder broadcast and CPA conflict alert."""

from dataclasses import dataclass
import json
import math
from typing import Optional

from swarm_net.models import Vec3


@dataclass(frozen=True)
class AdsbBroadcast:
    """ADS-B / RemoteID state broadcast from an aircraft or UAV."""

    icao_id: str
    position: Vec3
    velocity: Vec3
    timestamp: float
    squawk: str = "1200"


@dataclass(frozen=True)
class ConflictAlert:
    """Closest Point of Approach (CPA) conflict alert."""

    intruder_id: str
    time_to_cpa: float
    cpa_distance: float
    severity: str


def encode_broadcast(msg: AdsbBroadcast) -> str:
    """Serialize an AdsbBroadcast into a JSON string."""
    payload = {
        "icao_id": msg.icao_id,
        "pos": [msg.position.x, msg.position.y, msg.position.z],
        "vel": [msg.velocity.x, msg.velocity.y, msg.velocity.z],
        "ts": msg.timestamp,
        "squawk": msg.squawk,
    }
    return json.dumps(payload, separators=(",", ":"))


def decode_broadcast(raw: str) -> AdsbBroadcast:
    """Deserialize a JSON string into an AdsbBroadcast."""
    data = json.loads(raw)
    pos = data["pos"]
    vel = data["vel"]
    return AdsbBroadcast(
        icao_id=str(data["icao_id"]),
        position=Vec3(float(pos[0]), float(pos[1]), float(pos[2])),
        velocity=Vec3(float(vel[0]), float(vel[1]), float(vel[2])),
        timestamp=float(data["ts"]),
        squawk=str(data.get("squawk", "1200")),
    )
