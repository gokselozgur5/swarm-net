"""3D Line-of-Sight (L1) path-following and Proportional Navigation guidance."""

from __future__ import annotations

from dataclasses import dataclass
import math

from swarm_net.models import Vec3


@dataclass(frozen=True)
class LOSConfig:
    """Configuration for 3D L1 LOS and Proportional Navigation guidance."""

    lookahead_distance_m: float = 15.0
    cruise_speed_mps: float = 12.0
    max_accel_mps2: float = 10.0
    nav_gain: float = 3.0
    arrival_radius_m: float = 2.0


@dataclass(frozen=True)
class GuidanceCommand:
    """3D L1 Line-of-Sight path-following guidance output."""

    velocity_cmd: Vec3
    accel_cmd: Vec3
    cross_track_error_m: float
    lookahead_point: Vec3
    arrived: bool


@dataclass(frozen=True)
class InterceptCommand:
    """3D Proportional Navigation intercept guidance output."""

    velocity_cmd: Vec3
    accel_cmd: Vec3
    closing_speed_mps: float
    los_rate_rad_s: float
    range_m: float
