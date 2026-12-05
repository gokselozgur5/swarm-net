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

    def __post_init__(self) -> None:
        if not self.name or not self.name.strip():
            raise ValueError("subsystem name must be non-empty")
        if not math.isfinite(self.timeout_s) or self.timeout_s <= 0.0:
            raise ValueError("timeout_s must be finite and > 0")
        deadman = self.deadman_timeout_s
        if deadman is not None and (not math.isfinite(deadman) or deadman < self.timeout_s):
            raise ValueError("deadman_timeout_s must be finite and >= timeout_s")
        if not math.isfinite(self.warning_ratio) or not (0.0 < self.warning_ratio <= 1.0):
            raise ValueError("warning_ratio must be in (0.0, 1.0]")
        if not math.isfinite(self.escalation_interval_s) or self.escalation_interval_s < 0.0:
            raise ValueError("escalation_interval_s must be finite and >= 0")
        if self.recover_streak < 1:
            raise ValueError("recover_streak must be >= 1")
        if not self.escalation_ladder:
            raise ValueError("escalation_ladder must be non-empty")

    @property
    def effective_deadman_s(self) -> float:
        """Return explicit deadman timeout or default 2x heartbeat timeout."""
        return self.deadman_timeout_s if self.deadman_timeout_s is not None else self.timeout_s * 2.0
