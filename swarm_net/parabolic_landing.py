"""Ballistic parachute emergency descent and 2-sigma footprint predictor."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from swarm_net.models import Vec3


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_bound(value: float, name: str, positive: bool = False) -> None:
    _require_finite(value, name)
    if positive and value <= 0.0:
        raise ValueError(f"{name} must be positive")
    if not positive and value < 0.0:
        raise ValueError(f"{name} must be non-negative")


@dataclass(frozen=True)
class ParachuteConfig:
    """Physical and uncertainty parameters for ballistic parachute recovery."""

    mass_kg: float = 4.5
    canopy_area_m2: float = 2.5
    drag_coefficient: float = 1.35
    air_density_kg_m3: float = 1.225
    opening_delay_s: float = 1.0
    deployment_drag_factor: float = 0.5
    gravity_mps2: float = 9.80665
    wind_sigma_mps: float = 1.5
    position_sigma_m: float = 2.0
    delay_sigma_s: float = 0.25
    sink_sigma_fraction: float = 0.08

    def __post_init__(self) -> None:
        for a in ("mass_kg", "canopy_area_m2", "drag_coefficient", "air_density_kg_m3", "gravity_mps2"):
            _require_bound(getattr(self, a), a, positive=True)
        for a in ("opening_delay_s", "wind_sigma_mps", "position_sigma_m", "delay_sigma_s", "sink_sigma_fraction"):
            _require_bound(getattr(self, a), a, positive=False)
        if not math.isfinite(self.deployment_drag_factor) or not (0.0 <= self.deployment_drag_factor <= 1.0):
            raise ValueError("deployment_drag_factor must be in [0, 1]")