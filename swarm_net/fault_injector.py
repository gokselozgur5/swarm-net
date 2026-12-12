"""Chaos fault injector for packet drop, GPS spoofing, and motor brownout."""

from dataclasses import dataclass
from enum import Enum
import math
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
        if (
            not math.isfinite(now)
            or not math.isfinite(self.start_time)
            or (self.duration is not None and not math.isfinite(self.duration))
        ):
            raise ValueError("fault window must be finite")
        if now < self.start_time:
            return False
        if self.duration is not None and now >= self.start_time + self.duration:
            return False
        if self.target_id is not None and target_id != self.target_id:
            return False
        return True


class FaultInjector:
    """Deterministic chaos injector for swarm network and vehicle faults."""

    def __init__(self, seed: int = 42) -> None:
        self._rng = random.Random(seed)
        self._rules: Dict[str, FaultRule] = {}
        self.counts: Dict[FaultType, int] = {ft: 0 for ft in FaultType}

    def add_rule(self, rule: FaultRule) -> None:
        """Register or replace a fault rule by its rule_id."""
        self._rules[rule.rule_id] = rule

    def remove_rule(self, rule_id: str) -> bool:
        """Remove a rule by id, returning True if it existed."""
        return self._rules.pop(rule_id, None) is not None

    def _matching_rules(
        self, fault_type: FaultType, now: float, target_id: Optional[str]
    ) -> List[FaultRule]:
        return [
            r
            for r in self._rules.values()
            if r.fault_type == fault_type and r.is_active(now, target_id)
        ]

    def _triggers(self, rule: FaultRule) -> bool:
        if not math.isfinite(rule.probability):
            raise ValueError("fault probability must be finite")
        return self._rng.random() < max(0.0, min(1.0, rule.probability))

    def should_drop_packet(self, now: float, target_id: Optional[str] = None) -> bool:
        """Return True if a packet should be dropped under active rules."""
        for rule in self._matching_rules(FaultType.PACKET_DROP, now, target_id):
            if self._triggers(rule):
                self.counts[FaultType.PACKET_DROP] += 1
                return True
        return False

    def apply_gps_spoof(
        self, position: Vec3, now: float, target_id: Optional[str] = None
    ) -> Vec3:
        """Return position perturbed by any active GPS spoof rules."""
        if not (math.isfinite(position.x) and math.isfinite(position.y) and math.isfinite(position.z)):
            raise ValueError("spoof position must be finite")
        x, y, z = position.x, position.y, position.z
        for rule in self._matching_rules(FaultType.GPS_SPOOF, now, target_id):
            offset = rule.spoof_offset
            if not (math.isfinite(offset.x) and math.isfinite(offset.y) and math.isfinite(offset.z)):
                raise ValueError("spoof offset must be finite")
            if not self._triggers(rule):
                continue
            x += offset.x
            y += offset.y
            z += offset.z
            self.counts[FaultType.GPS_SPOOF] += 1
        return Vec3(x, y, z)

    def apply_motor_brownout(
        self, thrust: float, now: float, target_id: Optional[str] = None
    ) -> float:
        """Scale motor thrust by active brownout rules, clamped to [0.0, thrust]."""
        if not math.isfinite(thrust):
            raise ValueError("brownout thrust must be finite")
        factor = 1.0
        triggered = False
        for rule in self._matching_rules(FaultType.MOTOR_BROWNOUT, now, target_id):
            if not math.isfinite(rule.brownout_factor):
                raise ValueError("brownout factor must be finite")
            if not self._triggers(rule):
                continue
            factor *= max(0.0, min(1.0, rule.brownout_factor))
            triggered = True
        if triggered:
            self.counts[FaultType.MOTOR_BROWNOUT] += 1
        return max(0.0, thrust * factor)

    def active_faults(self, now: float, target_id: Optional[str] = None) -> List[FaultRule]:
        """Return all rules currently active at `now` for `target_id`."""
        return [r for r in self._rules.values() if r.is_active(now, target_id)]
