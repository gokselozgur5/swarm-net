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


def compute_cpa(
    own_pos: Vec3,
    own_vel: Vec3,
    intruder_pos: Vec3,
    intruder_vel: Vec3,
) -> tuple[float, float]:
    """Return (time_to_cpa, cpa_distance) in seconds and meters."""
    for vec in (own_pos, own_vel, intruder_pos, intruder_vel):
        if not (math.isfinite(vec.x) and math.isfinite(vec.y) and math.isfinite(vec.z)):
            raise ValueError("position and velocity components must be finite")
    rx = intruder_pos.x - own_pos.x
    ry = intruder_pos.y - own_pos.y
    rz = intruder_pos.z - own_pos.z
    vx = intruder_vel.x - own_vel.x
    vy = intruder_vel.y - own_vel.y
    vz = intruder_vel.z - own_vel.z
    v_sq = vx * vx + vy * vy + vz * vz
    if 0.0 < v_sq <= 1e-9:
        raise ValueError("relative speed squared must exceed 1e-9")
    if v_sq <= 1e-9:
        return 0.0, math.sqrt(rx * rx + ry * ry + rz * rz)
    t_cpa = max(0.0, -(rx * vx + ry * vy + rz * vz) / v_sq)
    dx = rx + vx * t_cpa
    dy = ry + vy * t_cpa
    dz = rz + vz * t_cpa
    return t_cpa, math.sqrt(dx * dx + dy * dy + dz * dz)


def evaluate_intruder(
    own_pos: Vec3,
    own_vel: Vec3,
    intruder: AdsbBroadcast,
    warn_distance: float = 50.0,
    critical_distance: float = 20.0,
    horizon: float = 30.0,
) -> Optional[ConflictAlert]:
    """Evaluate CPA against an intruder broadcast and return an alert if needed."""
    t_cpa, d_cpa = compute_cpa(own_pos, own_vel, intruder.position, intruder.velocity)
    if not math.isfinite(warn_distance):
        raise ValueError("warn_distance must be finite")
    if not math.isfinite(horizon):
        raise ValueError("horizon must be finite")
    if t_cpa > horizon or d_cpa > warn_distance:
        return None
    if not math.isfinite(critical_distance):
        raise ValueError("critical_distance must be finite")
    severity = "CRITICAL" if d_cpa <= critical_distance else "WARNING"
    return ConflictAlert(
        intruder_id=intruder.icao_id,
        time_to_cpa=t_cpa,
        cpa_distance=d_cpa,
        severity=severity,
    )
