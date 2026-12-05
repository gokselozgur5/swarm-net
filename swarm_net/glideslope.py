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
    """3D glideslope geometry errors relative to the approach corridor."""

    along_track_m: float
    lateral_error_m: float
    vertical_error_m: float
    nominal_altitude_m: float
    height_above_touchdown_m: float
    glide_angle_error_deg: float
    range_3d_m: float
