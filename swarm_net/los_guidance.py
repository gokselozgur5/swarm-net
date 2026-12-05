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


def _clamp_norm(v: Vec3, max_mag: float) -> Vec3:
    mag = _norm(v)
    return v if (mag <= max_mag or mag <= _EPS) else _scale(v, max_mag / mag)


def compute_l1_lookahead(
    pos: Vec3, seg_start: Vec3, seg_end: Vec3, lookahead_m: float
) -> tuple[CrossTrackResult, Vec3]:
    """Compute 3D L1 lookahead point along [seg_start, seg_end]."""
    cte = compute_cross_track_error(pos, seg_start, seg_end)
    seg = _sub(seg_end, seg_start)
    seg_len = _norm(seg)
    if seg_len <= _EPS:
        return cte, seg_end
    along = math.sqrt(max(0.0, lookahead_m * lookahead_m - cte.error_m * cte.error_m))
    advance = min(along, (1.0 - cte.progress) * seg_len)
    return cte, _add(cte.closest_point, _scale(seg, advance / seg_len))


def l1_los_guidance(
    pos: Vec3,
    vel: Vec3,
    seg_start: Vec3,
    seg_end: Vec3,
    config: LOSConfig = LOSConfig(),
) -> GuidanceCommand:
    """Compute 3D L1 Line-of-Sight velocity and acceleration commands."""
    cte, lookahead = compute_l1_lookahead(pos, seg_start, seg_end, config.lookahead_distance_m)
    if _norm(_sub(seg_end, pos)) <= config.arrival_radius_m:
        zero = Vec3(0.0, 0.0, 0.0)
        return GuidanceCommand(zero, zero, cte.error_m, seg_end, True)
    los = _sub(lookahead, pos)
    los_len = _norm(los)
    u_los = _scale(los, 1.0 / los_len) if los_len > _EPS else Vec3(0.0, 0.0, 0.0)
    v_cmd = _scale(u_los, config.cruise_speed_mps)
    v_mag = _norm(vel)
    if v_mag <= 1e-3 or los_len <= _EPS:
        return GuidanceCommand(v_cmd, _clamp_norm(_sub(v_cmd, vel), config.max_accel_mps2), cte.error_m, lookahead, False)
    u_v = _scale(vel, 1.0 / v_mag)
    lat_dir = _sub(u_los, _scale(u_v, _dot(u_los, u_v)))
    lat_norm = _norm(lat_dir)
    if _dot(u_los, u_v) < 0.0 and lat_norm > _EPS:
        lat_dir = _scale(lat_dir, 1.0 / lat_norm)
    a_raw = _scale(lat_dir, 2.0 * v_mag * v_mag / los_len)
    return GuidanceCommand(v_cmd, _clamp_norm(a_raw, config.max_accel_mps2), cte.error_m, lookahead, False)


