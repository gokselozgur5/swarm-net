"""Hybrid VTOL multirotor-to-fixed-wing airspeed transition blender."""

from dataclasses import dataclass
from enum import Enum
import math


class VtolMode(Enum):
    MULTIROTOR = "multirotor"
    TRANSITIONING = "transitioning"
    FIXED_WING = "fixed_wing"
    ABORTED = "aborted"


@dataclass(frozen=True)
class VtolTransitionConfig:
    v_blend_start_mps: float
    v_blend_end_mps: float
    hysteresis_mps: float
    timeout_s: float

    def __post_init__(self) -> None:
        vals = (self.v_blend_start_mps, self.v_blend_end_mps, self.hysteresis_mps, self.timeout_s)
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("config values must be finite")
        if self.v_blend_start_mps < 0.0 or self.v_blend_end_mps <= self.v_blend_start_mps:
            raise ValueError("invalid airspeed bounds")
        if self.hysteresis_mps < 0.0 or self.hysteresis_mps >= (self.v_blend_end_mps - self.v_blend_start_mps) * 0.5:
            raise ValueError("invalid hysteresis")
        if self.timeout_s <= 0.0:
            raise ValueError("timeout_s must be positive")


@dataclass(frozen=True)
class VtolBlendOutput:
    mode: VtolMode
    mc_weight: float
    fw_weight: float


class VtolTransitionBlender:
    """Airspeed-based control-authority blender with hysteresis and timeout abort."""

    def __init__(self, config: VtolTransitionConfig) -> None:
        self._config = config
        self._mode = VtolMode.MULTIROTOR
        self._elapsed_s = 0.0

    @property
    def mode(self) -> VtolMode:
        return self._mode

    def reset(self) -> None:
        self._mode = VtolMode.MULTIROTOR
        self._elapsed_s = 0.0

    def step(self, airspeed_mps: float, dt_s: float) -> VtolBlendOutput:
        if not (math.isfinite(airspeed_mps) and math.isfinite(dt_s)):
            raise ValueError("airspeed_mps and dt_s must be finite")
        if dt_s < 0.0:
            raise ValueError("dt_s must be non-negative")
        c = self._config
        if self._mode is VtolMode.MULTIROTOR and airspeed_mps >= c.v_blend_start_mps + c.hysteresis_mps:
            self._mode = VtolMode.TRANSITIONING
            self._elapsed_s = dt_s
        elif self._mode is VtolMode.TRANSITIONING:
            self._elapsed_s += dt_s
            if airspeed_mps >= c.v_blend_end_mps:
                self._mode = VtolMode.FIXED_WING
            elif self._elapsed_s >= c.timeout_s:
                self._mode = VtolMode.ABORTED
            elif airspeed_mps <= c.v_blend_start_mps - c.hysteresis_mps:
                self._mode = VtolMode.MULTIROTOR
                self._elapsed_s = 0.0
        elif self._mode is VtolMode.FIXED_WING and airspeed_mps <= c.v_blend_end_mps - c.hysteresis_mps:
            self._mode = VtolMode.TRANSITIONING
            self._elapsed_s = 0.0
        if self._mode in (VtolMode.MULTIROTOR, VtolMode.ABORTED):
            fw = 0.0
        elif self._mode is VtolMode.FIXED_WING:
            fw = 1.0
        else:
            fw = max(0.0, min(1.0, (airspeed_mps - c.v_blend_start_mps) / (c.v_blend_end_mps - c.v_blend_start_mps)))
        return VtolBlendOutput(mode=self._mode, mc_weight=1.0 - fw, fw_weight=fw)
