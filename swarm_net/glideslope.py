"""Precision approach and flare glideslope controller for UAV landing."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from swarm_net.models import Vec3


class ApproachPhase(str, Enum):
    """Operational phase of precision approach and landing."""

    APPROACH = "approach"
    FLARE = "flare"
    TOUCHDOWN = "touchdown"
    GO_AROUND = "go_around"


@dataclass(frozen=True)
class GlideslopeConfig:
    """Configuration for 3D glideslope tracking, flare, and go-around safety."""

    glideslope_deg: float = 6.0
    approach_speed_mps: float = 10.0
    flare_altitude_m: float = 3.0
    flare_tau_s: float = 1.2
    touchdown_sink_mps: float = 0.4
    max_descent_rate_mps: float = 4.0
    max_climb_rate_mps: float = 3.5
    go_around_climb_mps: float = 2.5
    kp_vertical: float = 0.8
    kp_lateral: float = 0.6
    max_vertical_error_m: float = 5.0
    max_lateral_error_m: float = 4.0
    max_sink_rate_mps: float = 5.0
    touchdown_altitude_m: float = 0.15



def validate_glideslope_config(cfg: GlideslopeConfig) -> None:
    """Validate glideslope angles, speeds, gains, and safety thresholds."""
    fields = (
        cfg.glideslope_deg,
        cfg.approach_speed_mps,
        cfg.flare_altitude_m,
        cfg.flare_tau_s,
        cfg.touchdown_sink_mps,
        cfg.max_descent_rate_mps,
        cfg.max_climb_rate_mps,
        cfg.go_around_climb_mps,
        cfg.kp_vertical,
        cfg.kp_lateral,
        cfg.max_vertical_error_m,
        cfg.max_lateral_error_m,
        cfg.max_sink_rate_mps,
        cfg.touchdown_altitude_m,
    )
    if not all(math.isfinite(val) for val in fields):
        raise ValueError("all glideslope config values must be finite")
    if not (0.0 < cfg.glideslope_deg <= 45.0):
        raise ValueError("glideslope_deg must be in (0, 45]")
    if cfg.approach_speed_mps <= 0.0 or cfg.flare_altitude_m <= 0.0 or cfg.flare_tau_s <= 0.0:
        raise ValueError("approach_speed_mps, flare_altitude_m, and flare_tau_s must be positive")
    if not (0.0 < cfg.touchdown_sink_mps <= cfg.max_descent_rate_mps):
        raise ValueError("touchdown_sink_mps must be in (0, max_descent_rate_mps]")
    if cfg.max_climb_rate_mps <= 0.0 or not (0.0 < cfg.go_around_climb_mps <= cfg.max_climb_rate_mps):
        raise ValueError("go_around_climb_mps must be in (0, max_climb_rate_mps]")
    if cfg.kp_vertical < 0.0 or cfg.kp_lateral < 0.0:
        raise ValueError("kp_vertical and kp_lateral must be non-negative")
    if cfg.max_vertical_error_m <= 0.0 or cfg.max_lateral_error_m <= 0.0 or cfg.max_sink_rate_mps <= 0.0:
        raise ValueError("go-around thresholds must be positive")
    if cfg.touchdown_altitude_m < 0.0 or cfg.touchdown_altitude_m >= cfg.flare_altitude_m:
        raise ValueError("touchdown_altitude_m must be in [0, flare_altitude_m)")


@dataclass(frozen=True)
class ApproachCorridor:
    """Touchdown aimpoint and inbound approach heading in radians."""

    touchdown: Vec3
    approach_heading_rad: float = 0.0


@dataclass(frozen=True)
class GlideslopeError:
    """3D glideslope geometry errors relative to the approach corridor.

    ``lateral_error_m`` is positive when the aircraft is to the right of the
    inbound course (matching Rust ``cross_track_err_m``).
    """

    along_track_m: float
    lateral_error_m: float
    vertical_error_m: float
    nominal_altitude_m: float
    height_above_touchdown_m: float
    glide_angle_error_deg: float
    range_3d_m: float


def _validate_vec3(v: Vec3, name: str) -> None:
    if not (math.isfinite(v.x) and math.isfinite(v.y) and math.isfinite(v.z)):
        raise ValueError(f"{name} components must be finite")


def _corridor_axes(heading_rad: float) -> tuple[float, float, float, float]:
    """Return unit (fwd_x, fwd_y, right_x, right_y) axes for inbound heading."""
    if not math.isfinite(heading_rad):
        raise ValueError("approach_heading_rad must be finite")
    fwd_x, fwd_y = math.cos(heading_rad), math.sin(heading_rad)
    return fwd_x, fwd_y, fwd_y, -fwd_x


def compute_glideslope_error(
    pos: Vec3, corridor: ApproachCorridor, cfg: GlideslopeConfig = GlideslopeConfig()
) -> GlideslopeError:
    """Compute 3D glideslope geometry errors relative to touchdown corridor."""
    validate_glideslope_config(cfg)
    _validate_vec3(pos, "pos")
    _validate_vec3(corridor.touchdown, "touchdown")
    fwd_x, fwd_y, right_x, right_y = _corridor_axes(corridor.approach_heading_rad)
    dx, dy = pos.x - corridor.touchdown.x, pos.y - corridor.touchdown.y
    along_track = -(dx * fwd_x + dy * fwd_y)
    lateral_err = dx * right_x + dy * right_y
    height_td = pos.z - corridor.touchdown.z
    nominal_alt = max(0.0, along_track) * math.tan(math.radians(cfg.glideslope_deg))
    angle_err = (
        math.degrees(math.atan2(height_td, along_track)) - cfg.glideslope_deg
        if along_track > 1e-6
        else 0.0
    )
    return GlideslopeError(
        along_track_m=along_track,
        lateral_error_m=lateral_err,
        vertical_error_m=height_td - nominal_alt,
        nominal_altitude_m=nominal_alt,
        height_above_touchdown_m=height_td,
        glide_angle_error_deg=angle_err,
        range_3d_m=pos.distance_to(corridor.touchdown),
    )


@dataclass(frozen=True)
class FlareProfile:
    """Exponential final flare vertical sink-rate and altitude profile."""

    target_altitude_m: float
    target_sink_mps: float
    flare_progress: float


def compute_flare_profile(
    height_above_td_m: float, cfg: GlideslopeConfig = GlideslopeConfig()
) -> FlareProfile:
    """Compute exponential final flare target sink rate from height above touchdown."""
    validate_glideslope_config(cfg)
    if not math.isfinite(height_above_td_m):
        raise ValueError("height_above_td_m must be finite")
    h = max(0.0, min(cfg.flare_altitude_m, height_above_td_m))
    nominal_sink = cfg.approach_speed_mps * math.tan(math.radians(cfg.glideslope_deg))
    entry_sink = max(cfg.touchdown_sink_mps, min(cfg.max_descent_rate_mps, nominal_sink))
    h_scale = cfg.flare_tau_s * max(cfg.touchdown_sink_mps, 0.5)
    denom = 1.0 - math.exp(-cfg.flare_altitude_m / h_scale)
    if 0.0 < denom <= 1e-9:
        raise ValueError("flare denominator must exceed 1e-9")
    blend = (1.0 - math.exp(-h / h_scale)) / denom if denom > 1e-9 else h / cfg.flare_altitude_m
    target_sink = cfg.touchdown_sink_mps + (entry_sink - cfg.touchdown_sink_mps) * blend
    return FlareProfile(
        target_altitude_m=cfg.flare_altitude_m * blend,
        target_sink_mps=target_sink,
        flare_progress=1.0 - (h / cfg.flare_altitude_m),
    )


def compute_descent_rate_cmd(
    error: GlideslopeError,
    cfg: GlideslopeConfig = GlideslopeConfig(),
    flare: FlareProfile | None = None,
) -> float:
    """Compute clamped vertical velocity command (negative is descent) in m/s."""
    validate_glideslope_config(cfg)
    if flare is None and not math.isfinite(error.vertical_error_m):
        raise ValueError("vertical_error_m must be finite")
    if flare is not None:
        raw_vz = -flare.target_sink_mps
    else:
        nominal_sink = cfg.approach_speed_mps * math.tan(math.radians(cfg.glideslope_deg))
        raw_vz = -nominal_sink - cfg.kp_vertical * error.vertical_error_m
    return max(-cfg.max_descent_rate_mps, min(cfg.max_climb_rate_mps, raw_vz))


@dataclass(frozen=True)
class GoAroundStatus:
    """Go-around safety evaluation and trigger reason."""

    triggered: bool
    reason: str | None


@dataclass(frozen=True)
class GlideslopeCommand:
    """Closed-loop precision approach and flare velocity command."""

    phase: ApproachPhase
    velocity_cmd: Vec3
    descent_rate_cmd_mps: float
    error: GlideslopeError
    go_around: GoAroundStatus


def evaluate_go_around(
    error: GlideslopeError,
    vel: Vec3,
    in_flare: bool,
    cfg: GlideslopeConfig = GlideslopeConfig(),
) -> GoAroundStatus:
    """Evaluate approach safety envelope and return go-around trigger status."""
    validate_glideslope_config(cfg)
    _validate_vec3(vel, "vel")
    if not math.isfinite(error.vertical_error_m):
        raise ValueError("vertical_error_m must be finite")
    if not math.isfinite(error.lateral_error_m):
        raise ValueError("lateral_error_m must be finite")
    if not math.isfinite(error.along_track_m):
        raise ValueError("along_track_m must be finite")
    if not math.isfinite(error.height_above_touchdown_m):
        raise ValueError("height_above_touchdown_m must be finite")
    if error.along_track_m < -cfg.max_lateral_error_m and error.height_above_touchdown_m > cfg.touchdown_altitude_m:
        return GoAroundStatus(True, "overshoot")
    if -vel.z > cfg.max_sink_rate_mps:
        return GoAroundStatus(True, "excessive_sink_rate")
    if abs(error.lateral_error_m) > cfg.max_lateral_error_m:
        return GoAroundStatus(True, "lateral_error")
    if error.vertical_error_m < -cfg.max_vertical_error_m:
        return GoAroundStatus(True, "vertical_error")
    if not in_flare and error.vertical_error_m > cfg.max_vertical_error_m:
        return GoAroundStatus(True, "vertical_error")
    return GoAroundStatus(False, None)


class GlideslopeController:
    """Stateful precision approach, exponential flare, and go-around controller."""

    def __init__(self, corridor: ApproachCorridor, config: GlideslopeConfig = GlideslopeConfig()) -> None:
        validate_glideslope_config(config)
        _validate_vec3(corridor.touchdown, "touchdown")
        _corridor_axes(corridor.approach_heading_rad)
        self.corridor = corridor
        self.config = config
        self.go_around_latched = False
        self.go_around_reason: str | None = None

    def reset(self) -> None:
        """Clear latched go-around state for a new approach."""
        self.go_around_latched = False
        self.go_around_reason = None

    def step(self, pos: Vec3, vel: Vec3) -> GlideslopeCommand:
        """Compute 3D velocity command, approach phase, and go-around status."""
        err = compute_glideslope_error(pos, self.corridor, self.config)
        fwd_x, fwd_y, right_x, right_y = _corridor_axes(self.corridor.approach_heading_rad)
        if not self.go_around_latched and err.height_above_touchdown_m <= self.config.touchdown_altitude_m and abs(err.lateral_error_m) <= self.config.max_lateral_error_m and abs(err.along_track_m) <= self.config.max_lateral_error_m:
            return GlideslopeCommand(ApproachPhase.TOUCHDOWN, Vec3(0.0, 0.0, 0.0), 0.0, err, GoAroundStatus(False, None))
        flare_along_limit = (
            self.config.flare_altitude_m / math.tan(math.radians(self.config.glideslope_deg))
            + self.config.max_lateral_error_m
        )
        in_flare = (
            0.0 < err.height_above_touchdown_m <= self.config.flare_altitude_m
            and -self.config.max_lateral_error_m <= err.along_track_m <= flare_along_limit
        )
        status = GoAroundStatus(True, self.go_around_reason) if self.go_around_latched else evaluate_go_around(err, vel, in_flare, self.config)
        if status.triggered:
            self.go_around_latched = True
            self.go_around_reason = status.reason
            v_ga = Vec3(fwd_x * self.config.approach_speed_mps, fwd_y * self.config.approach_speed_mps, self.config.go_around_climb_mps)
            return GlideslopeCommand(ApproachPhase.GO_AROUND, v_ga, -self.config.go_around_climb_mps, err, status)
        flare = compute_flare_profile(err.height_above_touchdown_m, self.config) if in_flare else None
        vz_cmd = compute_descent_rate_cmd(err, self.config, flare)
        v_lat = -self.config.kp_lateral * err.lateral_error_m
        v_fwd = self.config.approach_speed_mps if err.along_track_m > 0.0 else 0.0
        v_cmd = Vec3(fwd_x * v_fwd + right_x * v_lat, fwd_y * v_fwd + right_y * v_lat, vz_cmd)
        phase = ApproachPhase.FLARE if in_flare else ApproachPhase.APPROACH
        return GlideslopeCommand(phase, v_cmd, -vz_cmd, err, status)
