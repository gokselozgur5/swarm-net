"""Subsystem watchdog and failsafe matrix for swarm_net."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Callable


class HealthState(str, Enum):
    """Operational health state of a monitored subsystem."""

    NOMINAL = "nominal"
    DEGRADED = "degraded"
    FAILED = "failed"


class FailsafeAction(str, Enum):
    """Failsafe response triggered by subsystem degradation or failure."""

    NONE = "none"
    WARN = "warn"
    HOVER = "hover"
    RTL = "rtl"
    LAND = "land"


@dataclass(frozen=True)
class SubsystemConfig:
    """Watchdog thresholds and failsafe mapping for a subsystem."""

    name: str
    timeout_s: float
    degraded_action: FailsafeAction = FailsafeAction.WARN
    failed_action: FailsafeAction = FailsafeAction.RTL
    critical: bool = True


@dataclass
class SubsystemStatus:
    """Runtime watchdog state for a registered subsystem."""

    config: SubsystemConfig
    last_heartbeat: float = 0.0
    state: HealthState = HealthState.NOMINAL
    fault_count: int = 0
