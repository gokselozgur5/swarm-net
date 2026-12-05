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


@dataclass(frozen=True)
class DeadReckoningState:
    """Last valid contact kinematics and evaluation timestamp."""

    last_known_pos: Vec3
    velocity_mps: Vec3
    wind_mps: Vec3 = Vec3(0.0, 0.0, 0.0)
    last_contact_s: float = 0.0
    current_time_s: float = 0.0


@dataclass(frozen=True)
class BlackoutEstimate:
    """Evaluated RF blackout state, drift radius, and selected rally point."""

    elapsed_s: float
    in_blackout: bool
    estimated_pos: Vec3
    drift_radius_m: float
    selected_rally: Optional[RallyPoint]
    distance_to_rally_m: Optional[float]
    fallback_triggered: bool


def validate_blackout_config(cfg: BlackoutConfig) -> None:
    """Validate RF blackout timeout, drift, and clearance configuration."""
    fields = (
        cfg.blackout_timeout_s,
        cfg.base_drift_mps,
        cfg.wind_drift_gain,
        cfg.max_drift_radius_m,
        cfg.min_rally_clearance_m,
    )
    if not all(math.isfinite(val) for val in fields):
        raise ValueError("blackout config values must be finite")
    if cfg.blackout_timeout_s <= 0.0 or cfg.max_drift_radius_m <= 0.0:
        raise ValueError("blackout_timeout_s and max_drift_radius_m must be positive")
    if cfg.base_drift_mps < 0.0 or cfg.wind_drift_gain < 0.0 or cfg.min_rally_clearance_m < 0.0:
        raise ValueError("drift and clearance config values must be non-negative")
