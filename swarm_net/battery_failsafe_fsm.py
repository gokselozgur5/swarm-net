"""Multi-stage latched battery failsafe FSM with voltage-sag persistence."""

from dataclasses import dataclass
from enum import IntEnum
import math


class BatteryStage(IntEnum):
    NORMAL = 0
    WARN = 1
    LOW_RTL = 2
    CRITICAL_LAND = 3
    EMERGENCY_CUTOFF = 4


@dataclass(frozen=True)
class BatteryFailsafeConfig:
    warn_v: float
    low_rtl_v: float
    critical_land_v: float
    emergency_cutoff_v: float
    sag_persistence_sec: float

    def validate(self) -> None:
        vals = (
            self.warn_v,
            self.low_rtl_v,
            self.critical_land_v,
            self.emergency_cutoff_v,
            self.sag_persistence_sec,
        )
        if any(not math.isfinite(v) for v in vals):
            raise ValueError("non-finite configuration value")
        if self.sag_persistence_sec < 0.0:
            raise ValueError("sag_persistence_sec must be non-negative")
        if self.emergency_cutoff_v <= 0.0:
            raise ValueError("emergency_cutoff_v must be positive")
        if not (self.warn_v > self.low_rtl_v > self.critical_land_v > self.emergency_cutoff_v):
            raise ValueError("voltage thresholds must be strictly monotonic")


class BatteryFailsafeFsm:
    def __init__(self, config: BatteryFailsafeConfig) -> None:
        config.validate()
        self._config = config
        self._stage = BatteryStage.NORMAL
        self._sag_timer_sec = 0.0

    @property
    def stage(self) -> BatteryStage:
        return self._stage

    @property
    def sag_timer_sec(self) -> float:
        return self._sag_timer_sec

    def classify(self, voltage_v: float) -> BatteryStage:
        if not math.isfinite(voltage_v):
            raise ValueError("voltage_v must be finite")
        if voltage_v <= self._config.emergency_cutoff_v:
            return BatteryStage.EMERGENCY_CUTOFF
        if voltage_v <= self._config.critical_land_v:
            return BatteryStage.CRITICAL_LAND
        if voltage_v <= self._config.low_rtl_v:
            return BatteryStage.LOW_RTL
        if voltage_v <= self._config.warn_v:
            return BatteryStage.WARN
        return BatteryStage.NORMAL

    def update(self, voltage_v: float, dt_sec: float) -> BatteryStage:
        if not math.isfinite(voltage_v) or not math.isfinite(dt_sec):
            raise ValueError("non-finite input")
        if dt_sec < 0.0:
            raise ValueError("dt_sec must be non-negative")
        instantaneous = self.classify(voltage_v)
        if instantaneous > self._stage:
            self._sag_timer_sec += dt_sec
            if self._sag_timer_sec >= self._config.sag_persistence_sec:
                self._stage = instantaneous
                self._sag_timer_sec = 0.0
        else:
            self._sag_timer_sec = 0.0
        return self._stage

    def reset(self) -> None:
        self._stage = BatteryStage.NORMAL
        self._sag_timer_sec = 0.0
