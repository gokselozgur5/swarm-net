"""Fixed-capacity blackbox flight recorder with freeze-on-fault dump."""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
from enum import Enum
import hashlib
import json
import math
from typing import Any


class RecorderState(str, Enum):
    """Lifecycle state of the blackbox flight recorder."""

    ARMED = "armed"
    POST_CAPTURE = "post_capture"
    FROZEN = "frozen"


@dataclass(frozen=True)
class FlightRecorderConfig:
    """Capacity and pre/post-fault window limits for FlightRecorder."""

    capacity: int
    pre_fault_frames: int
    post_fault_frames: int = 0
    vehicle_id: str = "swarm-node"

    def __post_init__(self) -> None:
        if self.capacity < 1:
            raise ValueError("capacity must be >= 1")
        if self.pre_fault_frames < 0 or self.post_fault_frames < 0:
            raise ValueError("pre_fault_frames and post_fault_frames must be >= 0")
        if self.pre_fault_frames + self.post_fault_frames > self.capacity:
            raise ValueError("pre_fault_frames + post_fault_frames must be <= capacity")
        if not self.vehicle_id or not self.vehicle_id.strip():
            raise ValueError("vehicle_id must be non-empty")
