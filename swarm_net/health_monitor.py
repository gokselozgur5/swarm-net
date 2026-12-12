"""Subsystem watchdog and failsafe matrix for swarm_net."""

from __future__ import annotations

import math
import time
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


_ACTION_SEVERITY: dict[FailsafeAction, int] = {
    FailsafeAction.NONE: 0,
    FailsafeAction.WARN: 1,
    FailsafeAction.HOVER: 2,
    FailsafeAction.RTL: 3,
    FailsafeAction.LAND: 4,
}


class HealthMonitor:
    """Tracks subsystem heartbeats and resolves the highest-severity failsafe action."""

    def __init__(self, clock: Callable[[], float] | None = None) -> None:
        self._clock: Callable[[], float] = time.monotonic if clock is None else clock
        self._subsystems: dict[str, SubsystemStatus] = {}

    def _read_clock(self) -> float:
        now = self._clock()
        if not math.isfinite(now):
            raise ValueError("clock must be finite")
        return now

    def register(self, config: SubsystemConfig) -> None:
        """Register a subsystem. An identical configuration leaves status unchanged.

        A different configuration for the same name is rejected so a recorded
        failure stays until a real heartbeat recovery.
        """
        if not math.isfinite(config.timeout_s) or config.timeout_s <= 0.0:
            raise ValueError("timeout_s must be finite and > 0")
        existing = self._subsystems.get(config.name)
        if existing is not None:
            if existing.config != config:
                raise ValueError(
                    f"subsystem {config.name!r} is already registered with a different configuration"
                )
            return
        now = self._read_clock()
        self._subsystems[config.name] = SubsystemStatus(config=config, last_heartbeat=now)

    def heartbeat(self, name: str, degraded: bool = False) -> None:
        """Record a subsystem heartbeat and update its health state."""
        status = self._subsystems.get(name)
        if status is None:
            raise KeyError(f"Unknown subsystem: {name}")
        now = self._read_clock()
        status.last_heartbeat = now
        status.state = HealthState.DEGRADED if degraded else HealthState.NOMINAL

    def evaluate(self) -> tuple[dict[str, HealthState], FailsafeAction]:
        """Evaluate all subsystems and return states plus highest-severity failsafe action."""
        now = self._read_clock()
        states: dict[str, HealthState] = {}
        worst_action = FailsafeAction.NONE
        for name, status in self._subsystems.items():
            if now - status.last_heartbeat > status.config.timeout_s:
                if status.state != HealthState.FAILED:
                    status.fault_count += 1
                status.state = HealthState.FAILED
                action = status.config.failed_action
            elif status.state == HealthState.DEGRADED:
                action = status.config.degraded_action
            else:
                action = FailsafeAction.NONE
            states[name] = status.state
            if _ACTION_SEVERITY[action] > _ACTION_SEVERITY[worst_action]:
                worst_action = action
        return states, worst_action
