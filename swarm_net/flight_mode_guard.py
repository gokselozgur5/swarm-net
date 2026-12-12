"""Sensor-gated UAV flight-mode transition guard and failsafe downgrade."""

from dataclasses import dataclass
from enum import IntEnum, IntFlag
import math


class SensorHealth(IntFlag):
    NONE = 0
    IMU = 1 << 0
    BARO = 1 << 1
    GPS = 1 << 2
    COMPASS = 1 << 3
    RC_LINK = 1 << 4
    ALL = IMU | BARO | GPS | COMPASS | RC_LINK


class FlightMode(IntEnum):
    MANUAL = 0
    STABILIZE = 1
    ALT_HOLD = 2
    LOITER = 3
    AUTO = 4
    RTL = 5


REQUIRED_SENSORS: dict[FlightMode, SensorHealth] = {
    FlightMode.MANUAL: SensorHealth.RC_LINK,
    FlightMode.STABILIZE: SensorHealth.IMU | SensorHealth.RC_LINK,
    FlightMode.ALT_HOLD: SensorHealth.IMU | SensorHealth.BARO | SensorHealth.RC_LINK,
    FlightMode.LOITER: SensorHealth.ALL,
    FlightMode.AUTO: SensorHealth.IMU | SensorHealth.BARO | SensorHealth.GPS | SensorHealth.COMPASS,
    FlightMode.RTL: SensorHealth.IMU | SensorHealth.BARO | SensorHealth.GPS | SensorHealth.COMPASS,
}

FALLBACK_MODE: dict[FlightMode, FlightMode | None] = {
    FlightMode.AUTO: FlightMode.ALT_HOLD,
    FlightMode.LOITER: FlightMode.ALT_HOLD,
    FlightMode.RTL: FlightMode.ALT_HOLD,
    FlightMode.ALT_HOLD: FlightMode.STABILIZE,
    FlightMode.STABILIZE: FlightMode.MANUAL,
    FlightMode.MANUAL: None,
}


@dataclass(frozen=True)
class TransitionRecord:
    from_mode: FlightMode
    to_mode: FlightMode
    is_failsafe: bool
    reason: str


class FlightModeGuard:
    def __init__(self, mode: FlightMode, health: SensorHealth, max_history: int = 16) -> None:
        if not math.isfinite(max_history):
            raise ValueError("max_history must be finite")
        self.mode = mode
        self.health = health
        self.max_history = max(1, max_history)
        self.history: list[TransitionRecord] = []

    def request_mode(self, target: FlightMode) -> FlightMode:
        if target == self.mode:
            return self.mode
        required = REQUIRED_SENSORS[target]
        if (self.health & required) != required:
            raise ValueError(f"required sensors unhealthy for {target.name}")
        self._record(self.mode, target, False, "operator_request")
        self.mode = target
        return self.mode

    def update_health(self, health: SensorHealth) -> FlightMode | None:
        self.health = health
        required = REQUIRED_SENSORS[self.mode]
        if (self.health & required) == required:
            return None
        candidate = FALLBACK_MODE[self.mode]
        while candidate is not None:
            cand_req = REQUIRED_SENSORS[candidate]
            if (self.health & cand_req) == cand_req:
                self._record(self.mode, candidate, True, "sensor_failsafe")
                self.mode = candidate
                return candidate
            candidate = FALLBACK_MODE[candidate]
        return None

    def _record(self, from_mode: FlightMode, to_mode: FlightMode, is_failsafe: bool, reason: str) -> None:
        if len(self.history) >= self.max_history:
            self.history.pop(0)
        self.history.append(TransitionRecord(from_mode, to_mode, is_failsafe, reason))
