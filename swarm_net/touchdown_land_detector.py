"""Multirotor touchdown and landed state-machine detector."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class LandState(str, Enum):
    AIRBORNE = "airborne"
    GROUND_CONTACT = "ground_contact"
    MAYBE_LANDED = "maybe_landed"
    LANDED = "landed"


@dataclass(frozen=True)
class LandDetectorConfig:
    max_vz_mps: float = 0.35
    max_vxy_mps: float = 0.45
    max_throttle: float = 0.25
    ground_contact_dwell_s: float = 0.25
    maybe_landed_dwell_s: float = 0.50
    landed_dwell_s: float = 0.75

    def __post_init__(self) -> None:
        for name, val in (
            ("max_vz_mps", self.max_vz_mps),
            ("max_vxy_mps", self.max_vxy_mps),
            ("max_throttle", self.max_throttle),
            ("ground_contact_dwell_s", self.ground_contact_dwell_s),
            ("maybe_landed_dwell_s", self.maybe_landed_dwell_s),
            ("landed_dwell_s", self.landed_dwell_s),
        ):
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"{name} must be finite and positive")


class TouchdownLandDetector:
    def __init__(self, config: LandDetectorConfig | None = None) -> None:
        self.config = config or LandDetectorConfig()
        self.state = LandState.AIRBORNE
        self._dwell_s = 0.0

    def reset(self) -> None:
        self.state = LandState.AIRBORNE
        self._dwell_s = 0.0

    def update(self, vz_mps: float, vxy_mps: float, throttle: float, dt_s: float) -> LandState:
        if not (math.isfinite(vz_mps) and math.isfinite(vxy_mps) and math.isfinite(throttle)):
            raise ValueError("sensor sample must be finite")
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be finite and positive")
        in_envelope = (
            abs(vz_mps) <= self.config.max_vz_mps
            and vxy_mps <= self.config.max_vxy_mps
            and throttle <= self.config.max_throttle
        )
        if not in_envelope:
            self.reset()
            return self.state
        self._dwell_s += dt_s
        t_gc = self.config.ground_contact_dwell_s
        t_ml = t_gc + self.config.maybe_landed_dwell_s
        t_ld = t_ml + self.config.landed_dwell_s
        if self._dwell_s >= t_ld:
            self.state = LandState.LANDED
        elif self._dwell_s >= t_ml:
            self.state = LandState.MAYBE_LANDED
        elif self._dwell_s >= t_gc:
            self.state = LandState.GROUND_CONTACT
        else:
            self.state = LandState.AIRBORNE
        return self.state
