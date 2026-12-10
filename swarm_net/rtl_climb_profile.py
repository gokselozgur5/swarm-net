"""Three-phase Return-to-Launch (RTL) climb, cruise, and descent planner."""

from dataclasses import dataclass
from enum import Enum
import math


class RtlPhase(str, Enum):
    CLIMB = "climb"
    CRUISE_HOME = "cruise_home"
    DESCEND = "descend"
    LANDED = "landed"


@dataclass(frozen=True)
class RtlConfig:
    rtl_alt_m: float
    terrain_floor_m: float
    climb_rate_mps: float
    cruise_speed_mps: float
    descent_rate_mps: float
    arrival_radius_m: float
    landing_alt_m: float = 0.0

    def validate(self) -> None:
        fields = (
            self.rtl_alt_m,
            self.terrain_floor_m,
            self.climb_rate_mps,
            self.cruise_speed_mps,
            self.descent_rate_mps,
            self.arrival_radius_m,
            self.landing_alt_m,
        )
        if any(not math.isfinite(v) for v in fields):
            raise ValueError("all RTL config parameters must be finite")
        if self.climb_rate_mps <= 0.0 or self.cruise_speed_mps <= 0.0 or self.descent_rate_mps <= 0.0:
            raise ValueError("climb, cruise, and descent speeds must be positive")
        if self.terrain_floor_m < 0.0 or self.arrival_radius_m <= 0.0:
            raise ValueError("terrain floor must be non-negative and arrival radius positive")

    def safe_cruise_alt(self) -> float:
        return max(self.rtl_alt_m, self.terrain_floor_m)


@dataclass(frozen=True)
class RtlCommand:
    phase: RtlPhase
    target_alt_m: float
    target_groundspeed_mps: float
    target_climbrate_mps: float


class RtlPlanner:
    def __init__(self, config: RtlConfig) -> None:
        config.validate()
        self.config = config
        self.phase = RtlPhase.CLIMB

    def step(self, alt_m: float, dist_to_home_m: float) -> RtlCommand:
        if not math.isfinite(alt_m) or not math.isfinite(dist_to_home_m) or dist_to_home_m < 0.0:
            raise ValueError("altitude and distance must be finite and distance non-negative")
        safe_alt = self.config.safe_cruise_alt()
        if self.phase == RtlPhase.CLIMB and alt_m >= safe_alt - 0.5:
            self.phase = RtlPhase.CRUISE_HOME
        elif self.phase == RtlPhase.CRUISE_HOME and dist_to_home_m <= self.config.arrival_radius_m:
            self.phase = RtlPhase.DESCEND
        elif self.phase == RtlPhase.DESCEND and alt_m <= self.config.landing_alt_m + 0.2:
            self.phase = RtlPhase.LANDED

        if self.phase == RtlPhase.CLIMB:
            return RtlCommand(self.phase, safe_alt, 0.0, self.config.climb_rate_mps)
        if self.phase == RtlPhase.CRUISE_HOME:
            return RtlCommand(self.phase, safe_alt, self.config.cruise_speed_mps, 0.0)
        if self.phase == RtlPhase.DESCEND:
            return RtlCommand(self.phase, self.config.landing_alt_m, 0.0, -self.config.descent_rate_mps)
        return RtlCommand(self.phase, self.config.landing_alt_m, 0.0, 0.0)

    def estimate_eta_s(self, alt_m: float, dist_to_home_m: float) -> float:
        if not math.isfinite(alt_m) or not math.isfinite(dist_to_home_m) or dist_to_home_m < 0.0:
            raise ValueError("altitude and distance must be finite and distance non-negative")
        safe_alt = self.config.safe_cruise_alt()
        climb_t = max(0.0, safe_alt - alt_m) / self.config.climb_rate_mps if self.phase == RtlPhase.CLIMB else 0.0
        cruise_t = (
            max(0.0, dist_to_home_m - self.config.arrival_radius_m) / self.config.cruise_speed_mps
            if self.phase in (RtlPhase.CLIMB, RtlPhase.CRUISE_HOME)
            else 0.0
        )
        descent_start = safe_alt if self.phase in (RtlPhase.CLIMB, RtlPhase.CRUISE_HOME) else (alt_m if self.phase == RtlPhase.DESCEND else self.config.landing_alt_m)
        descend_t = max(0.0, descent_start - self.config.landing_alt_m) / self.config.descent_rate_mps
        return climb_t + cruise_t + descend_t
