"""ATAK/TAK Cursor-on-Target (CoT) XML event serializer for swarm entities."""

from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import math
import xml.etree.ElementTree as ET

from swarm_net.models import DroneState, Task, Vec3

EARTH_RADIUS_M = 6378137.0


@dataclass(frozen=True)
class CoTConfig:
    """Reference origin and timing configuration for CoT serialization."""

    origin_lat: float = 41.0082
    origin_lon: float = 28.9784
    origin_hae: float = 50.0
    stale_seconds: int = 30
    drone_type: str = "a-f-A-M-F-Q"
    task_type: str = "b-m-p-s-p-i"


def local_to_wgs84(pos: Vec3, cfg: CoTConfig) -> tuple[float, float, float]:
    """Convert local ENU meters (x=east, y=north, z=up) to WGS84 lat/lon/hae."""
    lat_rad = math.radians(cfg.origin_lat)
    d_lat = math.degrees(pos.y / EARTH_RADIUS_M)
    d_lon = math.degrees(pos.x / (EARTH_RADIUS_M * math.cos(lat_rad)))
    return (cfg.origin_lat + d_lat, cfg.origin_lon + d_lon, cfg.origin_hae + pos.z)


def _format_cot_time(dt: datetime) -> str:
    """Format a UTC datetime as an ISO-8601 CoT timestamp."""
    return dt.astimezone(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
