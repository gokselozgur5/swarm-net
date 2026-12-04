"""Chaos fault injector for packet drop, GPS spoofing, and motor brownout."""

from dataclasses import dataclass
from enum import Enum
import random
from typing import Dict, List, Optional

from swarm_net.models import Vec3


class FaultType(str, Enum):
    """Supported chaos fault categories."""

    PACKET_DROP = "packet_drop"
    GPS_SPOOF = "gps_spoof"
    MOTOR_BROWNOUT = "motor_brownout"


@dataclass(frozen=True)
class FaultRule:
    """Configuration for a scheduled or probabilistic fault injection rule."""

    rule_id: str
    fault_type: FaultType
    target_id: Optional[str] = None
    start_time: float = 0.0
    duration: Optional[float] = None
    probability: float = 1.0
    spoof_offset: Vec3 = Vec3(0.0, 0.0, 0.0)
    brownout_factor: float = 0.5

    def is_active(self, now: float, target_id: Optional[str] = None) -> bool:
        """Return True if this rule applies at timestamp `now` for `target_id`."""
        if now < self.start_time:
            return False
        if self.duration is not None and now >= self.start_time + self.duration:
            return False
        if self.target_id is not None and target_id != self.target_id:
            return False
        return True
