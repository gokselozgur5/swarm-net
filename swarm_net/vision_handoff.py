"""Vision detection handoff pipeline for autonomous nearest-drone tasking and CoT alerts."""

from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Optional

from swarm_net.cot import CoTConfig, task_to_cot
from swarm_net.models import DroneState, Task, Vec3


@dataclass(frozen=True)
class VisionDetection:
    """Single vision detection event from an onboard or edge detector."""

    detection_id: str
    label: str
    confidence: float
    target: Vec3
    source_drone_id: str


@dataclass(frozen=True)
class HandoffConfig:
    """Configuration for vision detection filtering and drone eligibility."""

    min_confidence: float = 0.65
    min_battery: float = 20.0
    cot_config: CoTConfig = CoTConfig()


@dataclass(frozen=True)
class HandoffResult:
    """Outcome of processing a vision detection event."""

    detection_id: str
    accepted: bool
    task: Optional[Task] = None
    assigned_drone_id: Optional[str] = None
    cot_xml: Optional[str] = None
    reason: str = ""


def filter_detections(
    detections: list[VisionDetection],
    min_confidence: float,
) -> list[VisionDetection]:
    """Return detections meeting the minimum confidence threshold."""
    return [d for d in detections if d.confidence >= min_confidence]


def select_nearest_drone(
    target: Vec3,
    drones: dict[str, DroneState],
    min_battery: float = 20.0,
) -> Optional[DroneState]:
    """Select the nearest alive, idle drone with sufficient battery."""
    candidates = [
        drone
        for drone in drones.values()
        if drone.alive and drone.battery >= min_battery and drone.active_task_id is None
    ]
    if not candidates:
        return None
    return min(candidates, key=lambda d: d.position.distance_to(target))
