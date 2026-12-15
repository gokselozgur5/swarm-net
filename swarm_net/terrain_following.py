"""AGL terrain-following radar and ridge clearance controller."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Callable, Union

from swarm_net.models import Vec3
from swarm_net.terrain import ElevationGrid

ElevationSource = Union[ElevationGrid, Callable[[float, float], float]]


class ClearanceStatus(str, Enum):
    """Terrain clearance alert state along the forward flight path."""

    NOMINAL = "nominal"
    CLIMB_ADVISORY = "climb_advisory"
    RIDGE_PULL_UP = "ridge_pull_up"
    MIN_AGL_BREACH = "min_agl_breach"


@dataclass(frozen=True)
class TerrainFollowingConfig:
    """Configuration for AGL terrain-following radar and ridge clearance."""

    target_agl_m: float = 25.0
    min_agl_m: float = 12.0
    clearance_margin_m: float = 4.0
    lookahead_time_s: float = 6.0
    min_lookahead_m: float = 20.0
    max_lookahead_m: float = 120.0
    sample_step_m: float = 5.0
    max_radar_range_m: float = 150.0
    kp_agl: float = 0.8
    max_climb_rate_mps: float = 5.0
    max_descent_rate_mps: float = 3.0


def validate_terrain_following_config(cfg: TerrainFollowingConfig) -> None:
    """Validate AGL targets, lookahead bounds, radar range, and rate limits."""
    fields = (
        cfg.target_agl_m, cfg.min_agl_m, cfg.clearance_margin_m,
        cfg.lookahead_time_s, cfg.min_lookahead_m, cfg.max_lookahead_m,
        cfg.sample_step_m, cfg.max_radar_range_m, cfg.kp_agl,
        cfg.max_climb_rate_mps, cfg.max_descent_rate_mps,
    )
    if not all(math.isfinite(v) for v in fields):
        raise ValueError("terrain-following configuration values must be finite")
    if cfg.min_agl_m <= 0.0 or cfg.target_agl_m < cfg.min_agl_m or cfg.clearance_margin_m < 0.0:
        raise ValueError("invalid AGL clearance configuration")
    if cfg.lookahead_time_s <= 0.0 or cfg.sample_step_m <= 0.0 or cfg.min_lookahead_m <= 0.0 or cfg.max_lookahead_m < cfg.min_lookahead_m:
        raise ValueError("invalid lookahead distance or sample_step_m")
    if cfg.max_radar_range_m <= 0.0 or cfg.kp_agl <= 0.0 or cfg.max_climb_rate_mps <= 0.0 or cfg.max_descent_rate_mps <= 0.0:
        raise ValueError("radar range, kp_agl, and vertical rate limits must be positive")


@dataclass(frozen=True)
class ElevationSample:
    """Single forward terrain elevation sample along the flight track."""
    distance_m: float
    x: float
    y: float
    elevation_m: float

@dataclass(frozen=True)
class LookaheadProfile:
    """Sampled forward terrain elevation profile and critical ridge summary."""
    samples: tuple[ElevationSample, ...]
    horizon_m: float
    ground_speed_mps: float
    local_elevation_m: float
    max_elevation_m: float
    critical_distance_m: float
    ridge_slope: float


def _resolve_elevation_fn(source: ElevationSource) -> Callable[[float, float], float]:
    return source.elevation_at if isinstance(source, ElevationGrid) else source


def sample_lookahead_profile(
    source: ElevationSource,
    pos: Vec3,
    vel: Vec3,
    cfg: TerrainFollowingConfig = TerrainFollowingConfig(),
    heading_rad: float = 0.0,
) -> LookaheadProfile:
    """Sample terrain elevation forward along the horizontal track."""
    validate_terrain_following_config(cfg)
    if not math.isfinite(vel.x) or not math.isfinite(vel.y):
        raise ValueError("vel.x and vel.y must be finite")
    if not math.isfinite(heading_rad):
        raise ValueError("heading_rad must be finite")
    if not math.isfinite(pos.x) or not math.isfinite(pos.y):
        raise ValueError("pos.x and pos.y must be finite")
    elev_fn = _resolve_elevation_fn(source)
    speed = math.hypot(vel.x, vel.y)
    if 0.0 < speed <= 1e-6:
        raise ValueError("ground speed must exceed 1e-6")
    ux, uy = (vel.x / speed, vel.y / speed) if speed > 1e-6 else (math.cos(heading_rad), math.sin(heading_rad))
    horizon = max(cfg.min_lookahead_m, min(cfg.max_lookahead_m, speed * cfg.lookahead_time_s))
    ratio = horizon / cfg.sample_step_m
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = whole
    steps = max(1, int(math.ceil(ratio)))
    samples_list: list[ElevationSample] = []
    for i in range(steps + 1):
        d = min(horizon, i * cfg.sample_step_m)
        px = pos.x + ux * d
        py = pos.y + uy * d
        elev = float(elev_fn(px, py))
        if not math.isfinite(elev):
            raise ValueError(f"terrain elevation sample must be finite (got {elev} at ({px}, {py}))")
        samples_list.append(ElevationSample(d, px, py, elev))
    samples = tuple(samples_list)
    local_elev = samples[0].elevation_m
    peak = max(samples, key=lambda s: s.elevation_m)
    if 0.0 < peak.distance_m <= 1e-6:
        raise ValueError("critical distance must exceed 1e-6")
    slope = (peak.elevation_m - local_elev) / peak.distance_m if peak.distance_m > 1e-6 else 0.0
    return LookaheadProfile(samples, horizon, speed, local_elev, peak.elevation_m, peak.distance_m, slope)


@dataclass(frozen=True)
class RadarReturn:
    """Downward AGL altimeter and forward-looking ridge radar return."""

    agl_m: float
    in_range: bool
    forward_ridge_dist_m: float
    forward_ridge_elev_m: float
    min_forward_clearance_m: float


def measure_agl_radar(
    pos: Vec3,
    profile: LookaheadProfile,
    cfg: TerrainFollowingConfig = TerrainFollowingConfig(),
    radar_agl_m: float | None = None,
) -> RadarReturn:
    """Synthesize or validate AGL radar altimeter and forward ridge return."""
    validate_terrain_following_config(cfg)
    if radar_agl_m is not None and not math.isfinite(radar_agl_m):
        raise ValueError("radar_agl_m must be finite")
    raw_agl = radar_agl_m if radar_agl_m is not None else (pos.z - profile.local_elevation_m)
    if not math.isfinite(raw_agl):
        raise ValueError("agl_m must be finite")
    in_range = raw_agl <= cfg.max_radar_range_m
    fwd = [s for s in profile.samples if 0.0 < s.distance_m <= cfg.max_radar_range_m]
    if not fwd:
        return RadarReturn(raw_agl, in_range, 0.0, profile.local_elevation_m, raw_agl)
    crit = min(fwd, key=lambda s: pos.z - s.elevation_m)
    return RadarReturn(raw_agl, in_range, crit.distance_m, crit.elevation_m, pos.z - crit.elevation_m)


@dataclass(frozen=True)
class ClearanceAlert:
    """Minimum AGL and predictive ridge clearance evaluation."""

    status: ClearanceStatus
    current_agl_m: float
    required_climb_mps: float
    target_envelope_z_m: float
    reason: str


def evaluate_clearance_guard(
    pos: Vec3,
    profile: LookaheadProfile,
    radar: RadarReturn,
    cfg: TerrainFollowingConfig = TerrainFollowingConfig(),
) -> ClearanceAlert:
    """Evaluate immediate min-AGL breach and forward ridge climb demand."""
    validate_terrain_following_config(cfg)
    if not math.isfinite(radar.agl_m) or not math.isfinite(radar.min_forward_clearance_m):
        raise ValueError("radar AGL and forward clearance must be finite")
    if not math.isfinite(profile.ground_speed_mps):
        raise ValueError("ground_speed_mps must be finite")
    for sample in profile.samples:
        if not math.isfinite(sample.elevation_m):
            raise ValueError("elevation_m must be finite")
        if not math.isfinite(sample.distance_m):
            raise ValueError("distance_m must be finite")
    if not math.isfinite(pos.z):
        raise ValueError("pos.z must be finite")
    req_climb = 0.0
    speed = profile.ground_speed_mps
    if 0.0 < speed <= 1e-6:
        raise ValueError("ground speed must exceed 1e-6")
    for sample in profile.samples:
        if sample.distance_m <= 0.0 or speed <= 1e-6:
            continue
        safe_z = sample.elevation_m + cfg.min_agl_m + cfg.clearance_margin_m
        req_climb = max(req_climb, (safe_z - pos.z) / (sample.distance_m / speed))
    envelope_z = max(s.elevation_m + cfg.target_agl_m for s in profile.samples)
    if radar.agl_m < cfg.min_agl_m:
        return ClearanceAlert(ClearanceStatus.MIN_AGL_BREACH, radar.agl_m, req_climb, envelope_z, "below_min_agl")
    if radar.min_forward_clearance_m < cfg.min_agl_m or req_climb >= 0.7 * cfg.max_climb_rate_mps:
        return ClearanceAlert(ClearanceStatus.RIDGE_PULL_UP, radar.agl_m, req_climb, envelope_z, "ridge_clearance_pull_up")
    if req_climb > 0.0 or radar.agl_m < cfg.target_agl_m - cfg.clearance_margin_m:
        return ClearanceAlert(ClearanceStatus.CLIMB_ADVISORY, radar.agl_m, req_climb, envelope_z, "rising_terrain")
    return ClearanceAlert(ClearanceStatus.NOMINAL, radar.agl_m, req_climb, envelope_z, "clear")


@dataclass(frozen=True)
class TerrainFollowCommand:
    """Output command and diagnostic state from terrain-following controller."""
    climb_rate_mps: float
    target_altitude_m: float
    agl_m: float
    status: ClearanceStatus
    profile: LookaheadProfile
    radar: RadarReturn
    alert: ClearanceAlert

def compute_climb_rate_cmd(pos: Vec3, alert: ClearanceAlert, cfg: TerrainFollowingConfig = TerrainFollowingConfig()) -> float:
    """Compute clamped vertical climb-rate command (m/s) for ridge clearance."""
    validate_terrain_following_config(cfg)
    if not math.isfinite(alert.target_envelope_z_m):
        raise ValueError("target_envelope_z_m must be finite")
    if not math.isfinite(alert.required_climb_mps):
        raise ValueError("required_climb_mps must be finite")
    if not math.isfinite(pos.z):
        raise ValueError("pos.z must be finite")
    raw = cfg.kp_agl * (alert.target_envelope_z_m - pos.z)
    if alert.status == ClearanceStatus.MIN_AGL_BREACH:
        raw = max(raw, alert.required_climb_mps, cfg.max_climb_rate_mps)
    elif alert.status in (ClearanceStatus.RIDGE_PULL_UP, ClearanceStatus.CLIMB_ADVISORY):
        raw = max(raw, alert.required_climb_mps)
    return max(-cfg.max_descent_rate_mps, min(cfg.max_climb_rate_mps, raw))

class TerrainFollowingController:
    """Stateful AGL terrain-following radar and ridge clearance controller."""

    def __init__(self, cfg: TerrainFollowingConfig = TerrainFollowingConfig()) -> None:
        validate_terrain_following_config(cfg)
        self.cfg = cfg
        self.breach_count = 0

    def reset(self) -> None:
        """Reset accumulated minimum-AGL breach counter."""
        self.breach_count = 0

    def step(
        self, pos: Vec3, vel: Vec3, source: ElevationSource, radar_agl_m: float | None = None, heading_rad: float = 0.0
    ) -> TerrainFollowCommand:
        """Sample forward terrain, evaluate AGL guard, and emit climb-rate command."""
        if not all(math.isfinite(v) for v in (pos.x, pos.y, pos.z, vel.x, vel.y, vel.z, heading_rad)):
            raise ValueError("pos, vel, and heading_rad must be finite")
        profile = sample_lookahead_profile(source, pos, vel, self.cfg, heading_rad=heading_rad)
        radar = measure_agl_radar(pos, profile, self.cfg, radar_agl_m=radar_agl_m)
        alert = evaluate_clearance_guard(pos, profile, radar, self.cfg)
        if alert.status == ClearanceStatus.MIN_AGL_BREACH:
            self.breach_count += 1
        vz = compute_climb_rate_cmd(pos, alert, self.cfg)
        return TerrainFollowCommand(vz, alert.target_envelope_z_m, radar.agl_m, alert.status, profile, radar, alert)
