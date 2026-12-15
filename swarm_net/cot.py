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


def _clamp_lat(lat: float) -> float:
    """Fold a latitude into the closed WGS84 range [-90, 90]."""
    if not math.isfinite(lat):
        raise ValueError("lat must be finite")
    return max(-90.0, min(90.0, lat))


def _wrap_lon(lon: float) -> float:
    """Wrap a longitude into the half-open WGS84 range [-180, 180)."""
    if not math.isfinite(lon):
        raise ValueError("lon must be finite")
    if -180.0 <= lon < 180.0:
        return lon
    wrapped = (lon + 180.0) % 360.0 - 180.0
    if wrapped >= 180.0:
        wrapped -= 360.0
    return wrapped


def local_to_wgs84(pos: Vec3, cfg: CoTConfig) -> tuple[float, float, float]:
    """Convert local ENU meters (x=east, y=north, z=up) to WGS84 lat/lon/hae."""
    if not all(
        math.isfinite(v)
        for v in (pos.x, pos.y, pos.z, cfg.origin_lat, cfg.origin_lon, cfg.origin_hae)
    ):
        raise ValueError("CoT coordinates must be finite")
    lat_rad = math.radians(cfg.origin_lat)
    d_lat = math.degrees(pos.y / EARTH_RADIUS_M)
    cos_lat = math.cos(lat_rad)
    d_lon = 0.0 if abs(cos_lat) < 1e-12 else math.degrees(pos.x / (EARTH_RADIUS_M * cos_lat))
    lat = _clamp_lat(cfg.origin_lat + d_lat)
    lon = _wrap_lon(cfg.origin_lon + d_lon)
    return (lat, lon, cfg.origin_hae + pos.z)


def _format_cot_time(dt: datetime) -> str:
    """Format a datetime as an ISO-8601 CoT timestamp. Naive values are UTC."""
    if dt.tzinfo is None or dt.tzinfo.utcoffset(dt) is None:
        dt = dt.replace(tzinfo=timezone.utc)
    else:
        dt = dt.astimezone(timezone.utc)
    return dt.strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def _build_cot_event(
    uid: str,
    cot_type: str,
    pos: Vec3,
    callsign: str,
    remarks: str,
    cfg: CoTConfig,
    now: datetime,
) -> str:
    """Build a serialized CoT XML event string."""
    lat, lon, hae = local_to_wgs84(pos, cfg)
    stale = now + timedelta(seconds=cfg.stale_seconds)
    event = ET.Element(
        "event",
        version="2.0",
        uid=uid,
        type=cot_type,
        how="m-g",
        time=_format_cot_time(now),
        start=_format_cot_time(now),
        stale=_format_cot_time(stale),
    )
    ET.SubElement(
        event,
        "point",
        lat=f"{lat:.7f}",
        lon=f"{lon:.7f}",
        hae=f"{hae:.2f}",
        ce="5.0",
        le="5.0",
    )
    detail = ET.SubElement(event, "detail")
    ET.SubElement(detail, "contact", callsign=callsign)
    ET.SubElement(detail, "remarks").text = remarks
    return ET.tostring(event, encoding="unicode")


def drone_to_cot_xml(
    drone: DroneState, cfg: CoTConfig = CoTConfig(), now: datetime | None = None
) -> str:
    """Serialize a DroneState into a CoT XML event string."""
    ts = now or datetime.now(timezone.utc)
    status = "alive" if drone.alive else "lost"
    remarks = f"battery={drone.battery:.1f}% status={status} task={drone.active_task_id or 'none'}"
    return _build_cot_event(f"swarm-{drone.drone_id}", cfg.drone_type, drone.position, drone.drone_id, remarks, cfg, ts)


def task_to_cot_xml(
    task: Task, cfg: CoTConfig = CoTConfig(), now: datetime | None = None
) -> str:
    """Serialize a Task waypoint into a CoT XML event string."""
    ts = now or datetime.now(timezone.utc)
    state = "completed" if task.completed else (f"assigned:{task.assigned_to}" if task.assigned_to else "pending")
    remarks = f"priority={task.priority} state={state}"
    return _build_cot_event(f"task-{task.task_id}", cfg.task_type, task.target, task.task_id, remarks, cfg, ts)


def swarm_to_cot_xml(
    drones: list[DroneState],
    tasks: list[Task] | None = None,
    cfg: CoTConfig = CoTConfig(),
    now: datetime | None = None,
) -> list[str]:
    """Serialize all drones and optional tasks into a list of CoT XML events."""
    ts = now or datetime.now(timezone.utc)
    events = [drone_to_cot_xml(drone, cfg=cfg, now=ts) for drone in drones]
    if tasks:
        events.extend(task_to_cot_xml(task, cfg=cfg, now=ts) for task in tasks)
    return events
