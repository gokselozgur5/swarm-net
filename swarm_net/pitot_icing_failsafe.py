"""Pitot-tube icing/blockage detector and synthetic airspeed failsafe."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Tuple


class PitotStatus(Enum):
    HEALTHY = "healthy"
    SUSPECTED_ICING = "suspected_icing"
    BLOCKED_FALLBACK = "blocked_fallback"


@dataclass(frozen=True)
class PitotFailsafeConfig:
    residual_threshold_mps: float = 4.0
    trigger_count: int = 3
    recovery_count: int = 5
    min_airspeed_mps: float = 5.0

    def validate(self) -> None:
        if not math.isfinite(self.residual_threshold_mps) or self.residual_threshold_mps <= 0.0:
            raise ValueError("residual_threshold_mps must be finite and positive")
        if not math.isfinite(self.min_airspeed_mps) or self.min_airspeed_mps < 0.0:
            raise ValueError("min_airspeed_mps must be finite and non-negative")
        if self.trigger_count <= 0 or self.recovery_count <= 0:
            raise ValueError("trigger_count and recovery_count must be positive")


@dataclass(frozen=True)
class PitotFailsafeOutput:
    airspeed_mps: float
    synthetic_airspeed_mps: float
    residual_mps: float
    status: PitotStatus
    using_fallback: bool


class PitotIcingFailsafe:
    def __init__(self, config: PitotFailsafeConfig = PitotFailsafeConfig()) -> None:
        config.validate()
        self.config = config
        self.status = PitotStatus.HEALTHY
        self._anomaly_streak = 0
        self._healthy_streak = 0

    @staticmethod
    def synthetic_airspeed(gps_vel: Tuple[float, float], wind_vel: Tuple[float, float]) -> float:
        if not all(math.isfinite(v) for v in (*gps_vel, *wind_vel)):
            raise ValueError("velocity components must be finite")
        return math.hypot(gps_vel[0] - wind_vel[0], gps_vel[1] - wind_vel[1])

    def update(self, pitot_ias_mps: float, gps_vel: Tuple[float, float], wind_vel: Tuple[float, float]) -> PitotFailsafeOutput:
        if not math.isfinite(pitot_ias_mps) or pitot_ias_mps < 0.0:
            raise ValueError("pitot_ias_mps must be finite and non-negative")
        synth = self.synthetic_airspeed(gps_vel, wind_vel)
        residual = abs(pitot_ias_mps - synth)
        anomalous = synth >= self.config.min_airspeed_mps and residual > self.config.residual_threshold_mps
        if anomalous:
            self._anomaly_streak += 1
            self._healthy_streak = 0
            if self._anomaly_streak >= self.config.trigger_count:
                self.status = PitotStatus.BLOCKED_FALLBACK
            elif self.status == PitotStatus.HEALTHY:
                self.status = PitotStatus.SUSPECTED_ICING
        else:
            self._anomaly_streak = 0
            self._healthy_streak += 1
            if (self.status == PitotStatus.BLOCKED_FALLBACK and self._healthy_streak >= self.config.recovery_count) or self.status == PitotStatus.SUSPECTED_ICING:
                self.status = PitotStatus.HEALTHY
        using_fallback = self.status == PitotStatus.BLOCKED_FALLBACK
        airspeed = synth if using_fallback else pitot_ias_mps
        return PitotFailsafeOutput(airspeed, synth, residual, self.status, using_fallback)
