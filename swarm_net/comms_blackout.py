"""RF communications blackout dead-reckoning and rally point fallback."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

from .models import Vec3


@dataclass(frozen=True)
class BlackoutConfig:
    """Configuration thresholds for RF blackout detection and drift growth."""

    blackout_timeout_s: float = 15.0
    base_drift_mps: float = 0.8
    wind_drift_gain: float = 0.15
    max_drift_radius_m: float = 250.0
    min_rally_clearance_m: float = 5.0


@dataclass(frozen=True)
class RallyPoint:
    """Candidate safe fallback rally waypoint."""

    rally_id: str
    position: Vec3
    safe_radius_m: float = 20.0
    priority: int = 1
    active: bool = True


@dataclass(frozen=True)
class HazardZone:
    """Spherical hazard or RF exclusion zone to avoid during fallback."""

    zone_id: str
    center: Vec3
    radius_m: float
