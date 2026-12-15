"""Thermal updraft detector and energy-saving soaring controller."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


@dataclass(frozen=True)
class ThermalSample:
    """Single flight telemetry sample for thermal estimation."""

    x: float
    y: float
    altitude_m: float
    vertical_speed_mps: float
    airspeed_mps: float


@dataclass(frozen=True)
class ThermalCore:
    """Estimated thermal updraft core center and strength."""

    x: float
    y: float
    strength_mps: float
    confidence: float


class ThermalDetector:
    """Detects thermal updrafts and estimates core centroid."""

    def __init__(self, min_lift_mps: float = 0.8, window: int = 8) -> None:
        if not math.isfinite(min_lift_mps) or min_lift_mps <= 0.0:
            raise ValueError("min_lift_mps must be a finite positive number")
        if not math.isfinite(window):
            raise ValueError("window must be finite")
        self.min_lift_mps = min_lift_mps
        self.window = max(1, window)
        self._samples: list[ThermalSample] = []

    def update(self, sample: ThermalSample) -> ThermalCore | None:
        """Ingest a telemetry sample and return estimated core if active."""
        if not all(
            math.isfinite(v)
            for v in (sample.x, sample.y, sample.altitude_m, sample.vertical_speed_mps, sample.airspeed_mps)
        ):
            raise ValueError("sample telemetry fields must be finite")
        self._samples.append(sample)
        if len(self._samples) > self.window:
            self._samples.pop(0)
        updrafts = [s for s in self._samples if s.vertical_speed_mps >= self.min_lift_mps]
        if not updrafts:
            return None
        total_w = sum(s.vertical_speed_mps for s in updrafts)
        cx = sum(s.x * s.vertical_speed_mps for s in updrafts) / total_w
        xs = [s.x for s in updrafts]
        speeds = [s.vertical_speed_mps for s in updrafts]
        if min(xs) == max(xs):
            cx = min(xs)
        elif min(speeds) == max(speeds):
            cx = sum(xs) / len(xs)
        cy = sum(s.y * s.vertical_speed_mps for s in updrafts) / total_w
        ys = [s.y for s in updrafts]
        if min(ys) == max(ys):
            cy = min(ys)
        elif min(speeds) == max(speeds):
            cy = sum(ys) / len(ys)
        strength = total_w / len(updrafts)
        if min(speeds) == max(speeds):
            strength = min(speeds)
        confidence = min(1.0, len(updrafts) / self.window)
        return ThermalCore(x=cx, y=cy, strength_mps=strength, confidence=confidence)


class SoarMode(str, Enum):
    """Operating mode for energy-saving soaring controller."""

    CRUISE = "cruise"
    THERMAL_ORBIT = "thermal_orbit"


@dataclass(frozen=True)
class SoarCommand:
    """Control output from the soaring controller."""

    mode: SoarMode
    throttle: float
    turn_rate_rad_s: float
    target_x: float | None = None
    target_y: float | None = None


class SoaringController:
    """Switches between cruise and thermal orbit to save propulsion energy."""

    def __init__(
        self,
        detector: ThermalDetector | None = None,
        cruise_throttle: float = 0.65,
        soar_throttle: float = 0.15,
        max_altitude_m: float = 400.0,
        orbit_radius_m: float = 35.0,
    ) -> None:
        if not math.isfinite(cruise_throttle):
            raise ValueError("cruise_throttle must be finite")
        if not math.isfinite(soar_throttle):
            raise ValueError("soar_throttle must be finite")
        if not math.isfinite(max_altitude_m):
            raise ValueError("max_altitude_m must be finite")
        if not math.isfinite(orbit_radius_m):
            raise ValueError("orbit_radius_m must be finite")
        self.detector = detector or ThermalDetector()
        self.cruise_throttle = cruise_throttle
        self.soar_throttle = soar_throttle
        self.max_altitude_m = max_altitude_m
        self.orbit_radius_m = max(5.0, orbit_radius_m)

    def step(self, sample: ThermalSample) -> SoarCommand:
        """Compute throttle and turn-rate command for current sample."""
        core = self.detector.update(sample)
        if core is None or sample.altitude_m >= self.max_altitude_m:
            return SoarCommand(mode=SoarMode.CRUISE, throttle=self.cruise_throttle, turn_rate_rad_s=0.0)
        turn_rate = math.copysign(sample.airspeed_mps / self.orbit_radius_m, 1.0)
        return SoarCommand(
            mode=SoarMode.THERMAL_ORBIT,
            throttle=self.soar_throttle,
            turn_rate_rad_s=turn_rate,
            target_x=core.x,
            target_y=core.y,
        )
