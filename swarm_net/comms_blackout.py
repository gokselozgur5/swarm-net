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


def _is_finite_vec3(vec: Vec3) -> bool:
    return math.isfinite(vec.x) and math.isfinite(vec.y) and math.isfinite(vec.z)


def compute_elapsed_blackout(last_contact_s: float, current_time_s: float) -> float:
    """Return elapsed seconds since last valid RF contact."""
    if not (math.isfinite(last_contact_s) and math.isfinite(current_time_s)):
        raise ValueError("timestamps must be finite")
    if current_time_s < last_contact_s:
        raise ValueError("current_time_s must not precede last_contact_s")
    return current_time_s - last_contact_s


def estimate_drift_radius(
    elapsed_s: float,
    wind_mps: Vec3 = Vec3(0.0, 0.0, 0.0),
    cfg: BlackoutConfig = BlackoutConfig(),
) -> float:
    """Compute bounded positional drift uncertainty radius (m) during blackout."""
    validate_blackout_config(cfg)
    if not math.isfinite(elapsed_s) or elapsed_s < 0.0:
        raise ValueError("elapsed_s must be finite and non-negative")
    if not _is_finite_vec3(wind_mps):
        raise ValueError("wind_mps components must be finite")
    wind_speed = math.sqrt(wind_mps.x ** 2 + wind_mps.y ** 2 + wind_mps.z ** 2)
    growth_rate = cfg.base_drift_mps + cfg.wind_drift_gain * wind_speed
    return min(cfg.max_drift_radius_m, growth_rate * elapsed_s)


def propagate_dead_reckoning(
    last_known_pos: Vec3,
    velocity_mps: Vec3,
    elapsed_s: float,
) -> Vec3:
    """Propagate position linearly from last known contact kinematics."""
    if not (_is_finite_vec3(last_known_pos) and _is_finite_vec3(velocity_mps)):
        raise ValueError("position and velocity components must be finite")
    if not math.isfinite(elapsed_s) or elapsed_s < 0.0:
        raise ValueError("elapsed_s must be finite and non-negative")
    return Vec3(
        last_known_pos.x + velocity_mps.x * elapsed_s,
        last_known_pos.y + velocity_mps.y * elapsed_s,
        last_known_pos.z + velocity_mps.z * elapsed_s,
    )
