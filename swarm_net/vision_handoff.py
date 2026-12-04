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
