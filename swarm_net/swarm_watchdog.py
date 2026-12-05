"""Multi-subsystem heartbeat and deadman watchdog with escalated recovery."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math


class SubsystemHealth(str, Enum):
    """Operational health tier for a monitored subsystem."""

    HEALTHY = "healthy"
    DEGRADED = "degraded"
    TIMED_OUT = "timed_out"
    DEAD = "dead"


class RecoveryAction(str, Enum):
    """Ordered failsafe and recovery actions triggered on watchdog escalation."""

    NONE = "none"
    WARN = "warn"
    RESTART_SUBSYSTEM = "restart_subsystem"
    FAILSAFE_HOLD = "failsafe_hold"
    RTL = "rtl"
    EMERGENCY_LAND = "emergency_land"
    KILL_SWITCH = "kill_switch"


@dataclass(frozen=True)
class SubsystemPolicy:
    """Timeout, deadman, escalation, and hysteresis policy for a subsystem."""

    name: str
    timeout_s: float
    deadman_timeout_s: float | None = None
    warning_ratio: float = 0.7
    escalation_ladder: tuple[RecoveryAction, ...] = (
        RecoveryAction.WARN,
        RecoveryAction.RESTART_SUBSYSTEM,
        RecoveryAction.FAILSAFE_HOLD,
        RecoveryAction.RTL,
    )
    escalation_interval_s: float = 2.0
    recover_streak: int = 2
    critical: bool = True
