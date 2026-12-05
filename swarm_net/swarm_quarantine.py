"""Byzantine and spoofed node quarantine with trust decay and rehabilitation."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import math

Point3D = tuple[float, float, float]


class NodeStatus(str, Enum):
    """Operational trust tier of a tracked swarm participant."""

    TRUSTED = "trusted"
    PROBATION = "probation"
    QUARANTINED = "quarantined"


class AnomalyReason(str, Enum):
    """Detected cause of telemetry distrust."""

    INVALID_SIGNATURE = "invalid_signature"
    POSITION_JUMP = "position_jump"
    TIMESTAMP_REPLAY = "timestamp_replay"
    STALE_DECAY = "stale_decay"
    MANUAL_OVERRIDE = "manual_override"


@dataclass(frozen=True)
class QuarantineConfig:
    """Thresholds, penalties, decay, and rehabilitation settings."""

    initial_trust: float = 1.0
    max_speed_mps: float = 45.0
    position_tolerance_m: float = 2.0
    jump_penalty: float = 0.35
    invalid_sig_penalty: float = 0.55
    replay_penalty: float = 0.30
    critical_jump_factor: float = 3.0
    critical_sig_failures: int = 2
    trust_decay_rate_per_s: float = 0.02
    stale_grace_s: float = 5.0
    recovery_step: float = 0.10
    quarantine_threshold: float = 0.35
    probation_threshold: float = 0.70
    rehab_threshold: float = 0.75
    cooldown_s: float = 15.0
    rehab_clean_streak: int = 4
