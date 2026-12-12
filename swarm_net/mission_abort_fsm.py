"""Deterministic safety-critical mission abort finite state machine."""

from dataclasses import dataclass
from enum import Enum, auto
import math


class MissionState(Enum):
    ACTIVE = auto()
    HOLDING = auto()
    RETURNING_TO_LAUNCH = auto()
    EMERGENCY_LANDING = auto()
    ABORTED = auto()


class AbortTrigger(Enum):
    NONE = 0
    COMMS_LOSS = 1
    LOW_BATTERY = 2
    OPERATOR_ABORT = 3
    GEOFENCE_BREACH = 3
    CRITICAL_BATTERY = 4
    HARDWARE_FAULT = 4


@dataclass(frozen=True)
class AbortConfig:
    hold_timeout_s: float = 15.0
    allow_resume_from_hold: bool = True


class MissionAbortFsm:
    """Deterministic FSM managing mission abort, RTL, and emergency landing."""

    def __init__(self, config: AbortConfig | None = None) -> None:
        self.config = config or AbortConfig()
        self.state = MissionState.ACTIVE
        self.active_trigger = AbortTrigger.NONE
        self._hold_elapsed_s = 0.0

    def evaluate(self, trigger: AbortTrigger, dt_s: float = 0.0) -> MissionState:
        if trigger.value > self.active_trigger.value:
            self.active_trigger = trigger
            if trigger == AbortTrigger.COMMS_LOSS:
                self._hold_elapsed_s = 0.0
                self.state = MissionState.HOLDING
            elif trigger in (AbortTrigger.LOW_BATTERY, AbortTrigger.GEOFENCE_BREACH):
                self.state = MissionState.RETURNING_TO_LAUNCH
            elif trigger == AbortTrigger.OPERATOR_ABORT:
                self.state = MissionState.ABORTED
            elif trigger in (AbortTrigger.CRITICAL_BATTERY, AbortTrigger.HARDWARE_FAULT):
                self.state = MissionState.EMERGENCY_LANDING
        elif self.state == MissionState.HOLDING and math.isfinite(dt_s) and dt_s > 0.0:
            if not math.isfinite(self.config.hold_timeout_s):
                raise ValueError("hold_timeout_s must be finite")
            self._hold_elapsed_s += dt_s
            if self._hold_elapsed_s >= self.config.hold_timeout_s:
                self.state = MissionState.RETURNING_TO_LAUNCH
        return self.state

    def resume(self) -> MissionState:
        if self.state != MissionState.HOLDING or not self.config.allow_resume_from_hold:
            raise RuntimeError("cannot resume from current state")
        self.state = MissionState.ACTIVE
        self.active_trigger = AbortTrigger.NONE
        self._hold_elapsed_s = 0.0
        return self.state
