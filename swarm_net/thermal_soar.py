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
        self.min_lift_mps = min_lift_mps
        self.window = max(1, window)
        self._samples: list[ThermalSample] = []

    def update(self, sample: ThermalSample) -> ThermalCore | None:
        """Ingest a telemetry sample and return estimated core if active."""
        self._samples.append(sample)
        if len(self._samples) > self.window:
            self._samples.pop(0)
        updrafts = [s for s in self._samples if s.vertical_speed_mps >= self.min_lift_mps]
        if not updrafts:
            return None
        total_w = sum(s.vertical_speed_mps for s in updrafts)
        cx = sum(s.x * s.vertical_speed_mps for s in updrafts) / total_w
        cy = sum(s.y * s.vertical_speed_mps for s in updrafts) / total_w
        strength = total_w / len(updrafts)
        confidence = min(1.0, len(updrafts) / self.window)
        return ThermalCore(x=cx, y=cy, strength_mps=strength, confidence=confidence)
