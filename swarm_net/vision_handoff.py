"""Vision detection handoff pipeline for autonomous nearest-drone tasking and CoT alerts."""

from dataclasses import dataclass
from datetime import datetime, timezone
import math
from typing import Optional

from swarm_net.cot import CoTConfig, task_to_cot_xml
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
    if not math.isfinite(min_confidence):
        return []
    return [
        d
        for d in detections
        if math.isfinite(d.confidence) and d.confidence >= min_confidence
    ]


def select_nearest_drone(
    target: Vec3,
    drones: dict[str, DroneState],
    min_battery: float = 20.0,
) -> Optional[DroneState]:
    """Select the nearest alive, idle drone with sufficient battery."""
    if not target.is_finite():
        return None
    if not math.isfinite(min_battery):
        raise ValueError("min_battery must be finite")
    candidates = [
        drone
        for drone in drones.values()
        if drone.is_alive()
        and drone.position_is_finite()
        and (charge := drone.charge()) is not None
        and charge >= min_battery
        and drone.active_task_id is None
    ]
    if not candidates:
        return None
    return min(candidates, key=lambda d: (d.position.distance_to(target), d.drone_id))


class VisionHandoffPipeline:
    """Pipeline converting vision detections into drone tasks and CoT alerts."""

    def __init__(self, config: Optional[HandoffConfig] = None) -> None:
        self.config = config or HandoffConfig()

    def process_detection(
        self,
        detection: VisionDetection,
        drones: dict[str, DroneState],
        now: Optional[datetime] = None,
    ) -> HandoffResult:
        """Filter a detection, task the nearest eligible drone, and emit CoT XML."""
        if not math.isfinite(self.config.min_confidence):
            raise ValueError("min_confidence must be finite")
        if not math.isfinite(detection.confidence) or not (
            detection.confidence >= self.config.min_confidence
        ):
            return HandoffResult(
                detection_id=detection.detection_id,
                accepted=False,
                reason="below_confidence_threshold",
            )
        if not detection.target.is_finite():
            return HandoffResult(
                detection_id=detection.detection_id,
                accepted=False,
                reason="invalid_target",
            )
        drone = select_nearest_drone(
            detection.target, drones, min_battery=self.config.min_battery
        )
        if drone is None:
            return HandoffResult(
                detection_id=detection.detection_id,
                accepted=False,
                reason="no_eligible_drone",
            )
        task = Task(
            task_id=f"vision-{detection.detection_id}",
            target=detection.target,
            priority=2,
            assigned_to=drone.drone_id,
        )
        drone.active_task_id = task.task_id
        ts = now or datetime.now(timezone.utc)
        cot_xml = task_to_cot_xml(task, self.config.cot_config, now=ts)
        return HandoffResult(
            detection_id=detection.detection_id,
            accepted=True,
            task=task,
            assigned_drone_id=drone.drone_id,
            cot_xml=cot_xml,
            reason="assigned",
        )

    def process_batch(
        self,
        detections: list[VisionDetection],
        drones: dict[str, DroneState],
        now: Optional[datetime] = None,
    ) -> list[HandoffResult]:
        """Process multiple detections in order."""
        return [self.process_detection(d, drones, now=now) for d in detections]
