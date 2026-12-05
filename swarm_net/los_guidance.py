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


_EPS = 1e-9


@dataclass(frozen=True)
class CrossTrackResult:
    """Projection of a 3D position onto a path segment."""

    error_m: float
    closest_point: Vec3
    progress: float


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)


def _add(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z)


def _scale(v: Vec3, s: float) -> Vec3:
    return Vec3(v.x * s, v.y * s, v.z * s)


def _dot(a: Vec3, b: Vec3) -> float:
    return a.x * b.x + a.y * b.y + a.z * b.z


def _norm(v: Vec3) -> float:
    return math.sqrt(_dot(v, v))


def compute_cross_track_error(pos: Vec3, seg_start: Vec3, seg_end: Vec3) -> CrossTrackResult:
    """Project pos onto segment [seg_start, seg_end] and return cross-track metrics."""
    seg = _sub(seg_end, seg_start)
    seg_len_sq = _dot(seg, seg)
    if seg_len_sq <= _EPS:
        return CrossTrackResult(_norm(_sub(pos, seg_start)), seg_start, 1.0)
    t = max(0.0, min(1.0, _dot(_sub(pos, seg_start), seg) / seg_len_sq))
    closest = _add(seg_start, _scale(seg, t))
    return CrossTrackResult(_norm(_sub(pos, closest)), closest, t)

