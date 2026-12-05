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


def is_rally_point_safe(
    rally: RallyPoint,
    drift_radius_m: float,
    hazards: Sequence[HazardZone] = (),
    min_clearance_m: float = 5.0,
) -> bool:
    """Return True when an active rally point clears all hazards with drift margin."""
    if not rally.rally_id.strip():
        raise ValueError("rally_id must not be empty")
    if not _is_finite_vec3(rally.position) or not math.isfinite(rally.safe_radius_m) or rally.safe_radius_m < 0.0:
        raise ValueError("rally position must be finite and safe_radius_m non-negative")
    if not (math.isfinite(drift_radius_m) and math.isfinite(min_clearance_m)) or drift_radius_m < 0.0 or min_clearance_m < 0.0:
        raise ValueError("drift_radius_m and min_clearance_m must be finite and non-negative")
    if not rally.active:
        return False
    for hazard in hazards:
        if not _is_finite_vec3(hazard.center) or not math.isfinite(hazard.radius_m) or hazard.radius_m < 0.0:
            raise ValueError("hazard center must be finite and radius_m non-negative")
        required_dist = hazard.radius_m + drift_radius_m + min_clearance_m
        if rally.position.distance_to(hazard.center) < required_dist:
            return False
    return True


def select_nearest_safe_rally(
    estimated_pos: Vec3,
    drift_radius_m: float,
    rally_points: Sequence[RallyPoint],
    hazards: Sequence[HazardZone] = (),
    cfg: BlackoutConfig = BlackoutConfig(),
) -> Optional[tuple[RallyPoint, float]]:
    """Select the nearest active rally point clearing all hazards, or None."""
    validate_blackout_config(cfg)
    if not _is_finite_vec3(estimated_pos):
        raise ValueError("estimated_pos must be finite")
    candidates: list[tuple[float, int, str, RallyPoint]] = []
    for rally in rally_points:
        if is_rally_point_safe(rally, drift_radius_m, hazards, cfg.min_rally_clearance_m):
            dist = estimated_pos.distance_to(rally.position)
            candidates.append((dist, -rally.priority, rally.rally_id, rally))
    if not candidates:
        return None
    dist, _, _, best = min(candidates, key=lambda item: (item[0], item[1], item[2]))
    return best, dist


def evaluate_blackout(
    state: DeadReckoningState,
    rally_points: Sequence[RallyPoint],
    hazards: Sequence[HazardZone] = (),
    cfg: BlackoutConfig = BlackoutConfig(),
) -> BlackoutEstimate:
    """Evaluate RF blackout elapsed time, dead-reckoning drift, and rally fallback."""
    validate_blackout_config(cfg)
    elapsed_s = compute_elapsed_blackout(state.last_contact_s, state.current_time_s)
    estimated_pos = propagate_dead_reckoning(state.last_known_pos, state.velocity_mps, elapsed_s)
    drift_radius_m = estimate_drift_radius(elapsed_s, state.wind_mps, cfg)
    in_blackout = elapsed_s >= cfg.blackout_timeout_s
    selected: Optional[RallyPoint] = None
    dist_to_rally: Optional[float] = None
    if in_blackout:
        match = select_nearest_safe_rally(estimated_pos, drift_radius_m, rally_points, hazards, cfg)
        if match is not None:
            selected, dist_to_rally = match
    return BlackoutEstimate(
        elapsed_s=elapsed_s,
        in_blackout=in_blackout,
        estimated_pos=estimated_pos,
        drift_radius_m=drift_radius_m,
        selected_rally=selected,
        distance_to_rally_m=dist_to_rally,
        fallback_triggered=in_blackout and selected is not None,
    )


class BlackoutTracker:
    """Stateful per-UAV tracker for RF link loss, drift, and rally fallback."""

    def __init__(self, cfg: BlackoutConfig = BlackoutConfig()) -> None:
        validate_blackout_config(cfg)
        self.cfg = cfg
        self._last_pos: Optional[Vec3] = None
        self._last_vel: Optional[Vec3] = None
        self._last_contact_s: Optional[float] = None

    def record_contact(self, pos: Vec3, velocity_mps: Vec3, timestamp_s: float) -> None:
        """Record a fresh valid RF telemetry contact."""
        if not (_is_finite_vec3(pos) and _is_finite_vec3(velocity_mps) and math.isfinite(timestamp_s)):
            raise ValueError("contact pose, velocity, and timestamp must be finite")
        if self._last_contact_s is not None and timestamp_s < self._last_contact_s:
            raise ValueError("timestamp_s must be non-decreasing")
        self._last_pos = pos
        self._last_vel = velocity_mps
        self._last_contact_s = timestamp_s

    def step(
        self,
        current_time_s: float,
        rally_points: Sequence[RallyPoint],
        hazards: Sequence[HazardZone] = (),
        wind_mps: Vec3 = Vec3(0.0, 0.0, 0.0),
    ) -> BlackoutEstimate:
        """Evaluate dead-reckoning and rally fallback at current_time_s."""
        if self._last_pos is None or self._last_vel is None or self._last_contact_s is None:
            raise ValueError("no RF contact recorded yet")
        state = DeadReckoningState(
            last_known_pos=self._last_pos,
            velocity_mps=self._last_vel,
            wind_mps=wind_mps,
            last_contact_s=self._last_contact_s,
            current_time_s=current_time_s,
        )
        return evaluate_blackout(state, rally_points, hazards, self.cfg)
