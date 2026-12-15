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


def _components_finite(v: Vec3) -> bool:
    return math.isfinite(v.x) and math.isfinite(v.y) and math.isfinite(v.z)


def compute_cross_track_error(pos: Vec3, seg_start: Vec3, seg_end: Vec3) -> CrossTrackResult:
    """Project pos onto segment [seg_start, seg_end] and return cross-track metrics."""
    if not (
        _components_finite(pos)
        and _components_finite(seg_start)
        and _components_finite(seg_end)
    ):
        raise ValueError("position and segment endpoints must be finite")
    seg = _sub(seg_end, seg_start)
    seg_len_sq = _dot(seg, seg)
    if 0.0 < seg_len_sq <= _EPS:
        raise ValueError("segment length squared must exceed 1e-9")
    if seg_len_sq <= _EPS:
        return CrossTrackResult(_norm(_sub(pos, seg_start)), seg_start, 1.0)
    t = max(0.0, min(1.0, _dot(_sub(pos, seg_start), seg) / seg_len_sq))
    closest = _add(seg_start, _scale(seg, t))
    return CrossTrackResult(_norm(_sub(pos, closest)), closest, t)


def _clamp_norm(v: Vec3, max_mag: float) -> Vec3:
    if not math.isfinite(max_mag):
        raise ValueError("max_mag must be finite")
    mag = _norm(v)
    if max_mag < mag <= _EPS:
        raise ValueError("acceleration norm must exceed 1e-9")
    return v if (mag <= max_mag or mag <= _EPS) else _scale(v, max_mag / mag)


def compute_l1_lookahead(
    pos: Vec3, seg_start: Vec3, seg_end: Vec3, lookahead_m: float
) -> tuple[CrossTrackResult, Vec3]:
    """Compute 3D L1 lookahead point along [seg_start, seg_end]."""
    if not math.isfinite(lookahead_m):
        raise ValueError("lookahead_m must be finite")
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
    if not math.isfinite(config.lookahead_distance_m) or config.lookahead_distance_m <= 0.0:
        raise ValueError("lookahead_distance_m must be positive")
    if not math.isfinite(config.max_accel_mps2) or config.max_accel_mps2 <= 0.0:
        raise ValueError("max_accel_mps2 must be positive")
    if not math.isfinite(config.cruise_speed_mps) or config.cruise_speed_mps <= 0.0:
        raise ValueError("cruise_speed_mps must be positive")
    if not (
        _components_finite(pos)
        and _components_finite(vel)
        and _components_finite(seg_start)
        and _components_finite(seg_end)
    ):
        raise ValueError("position, velocity, and segment endpoints must be finite")
    cte, lookahead = compute_l1_lookahead(pos, seg_start, seg_end, config.lookahead_distance_m)
    if not math.isfinite(config.arrival_radius_m) or config.arrival_radius_m < 0.0:
        raise ValueError("arrival_radius_m must be non-negative")
    if _norm(_sub(seg_end, pos)) <= config.arrival_radius_m:
        zero = Vec3(0.0, 0.0, 0.0)
        return GuidanceCommand(zero, zero, cte.error_m, seg_end, True)
    los = _sub(lookahead, pos)
    los_len = _norm(los)
    if 0.0 < los_len <= _EPS:
        raise ValueError("line of sight length must exceed 1e-9")
    u_los = _scale(los, 1.0 / los_len) if los_len > _EPS else Vec3(0.0, 0.0, 0.0)
    v_cmd = _scale(u_los, config.cruise_speed_mps)
    v_mag = _norm(vel)
    if 0.0 < v_mag <= _EPS:
        raise ValueError("speed must exceed 1e-9")
    if v_mag <= _EPS or los_len <= _EPS:
        return GuidanceCommand(v_cmd, _clamp_norm(_sub(v_cmd, vel), config.max_accel_mps2), cte.error_m, lookahead, False)
    u_v = _scale(vel, 1.0 / v_mag)
    lat_dir = _sub(u_los, _scale(u_v, _dot(u_los, u_v)))
    lat_norm = _norm(lat_dir)
    if _dot(u_los, u_v) < 0.0:
        if lat_norm > _EPS:
            lat_dir = _scale(lat_dir, 1.0 / lat_norm)
        else:
            axis = Vec3(1.0, 0.0, 0.0) if abs(u_v.x) < 0.9 else Vec3(0.0, 1.0, 0.0)
            ortho = _sub(axis, _scale(u_v, _dot(u_v, axis)))
            lat_dir = _scale(ortho, 1.0 / _norm(ortho))
    denom = max(los_len, config.lookahead_distance_m * 0.25)
    a_raw = _scale(lat_dir, 2.0 * v_mag * v_mag / denom)
    return GuidanceCommand(v_cmd, _clamp_norm(a_raw, config.max_accel_mps2), cte.error_m, lookahead, False)


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)


def pn_intercept_guidance(
    pursuer_pos: Vec3,
    pursuer_vel: Vec3,
    target_pos: Vec3,
    target_vel: Vec3,
    config: LOSConfig = LOSConfig(),
) -> InterceptCommand:
    """Compute 3D True Proportional Navigation intercept guidance command."""
    if not math.isfinite(config.nav_gain) or config.nav_gain <= 0.0:
        raise ValueError("nav_gain must be positive")
    if not math.isfinite(config.cruise_speed_mps) or config.cruise_speed_mps <= 0.0:
        raise ValueError("cruise_speed_mps must be positive")
    if not math.isfinite(config.max_accel_mps2) or config.max_accel_mps2 <= 0.0:
        raise ValueError("max_accel_mps2 must be positive")
    if not (
        _components_finite(pursuer_pos)
        and _components_finite(pursuer_vel)
        and _components_finite(target_pos)
        and _components_finite(target_vel)
    ):
        raise ValueError("pursuer and target position and velocity must be finite")
    r = _sub(target_pos, pursuer_pos)
    rng = _norm(r)
    if 0.0 < rng <= _EPS:
        raise ValueError("range must exceed 1e-9")
    if rng <= _EPS:
        zero = Vec3(0.0, 0.0, 0.0)
        return InterceptCommand(zero, zero, 0.0, 0.0, 0.0)
    r_hat = _scale(r, 1.0 / rng)
    v_rel = _sub(target_vel, pursuer_vel)
    closing = -_dot(v_rel, r_hat)
    omega = _scale(_cross(r, v_rel), 1.0 / (rng * rng))
    los_rate = _norm(omega)
    pursuer_speed = _norm(pursuer_vel)
    if 0.0 < pursuer_speed <= _EPS:
        raise ValueError("pursuer speed must exceed 1e-9")
    if 0.0 < closing <= _EPS:
        raise ValueError("closing speed must exceed 1e-9")
    if closing > _EPS and pursuer_speed > _EPS:
        a_raw = _scale(_cross(omega, r_hat), config.nav_gain * closing)
        steer = _add(pursuer_vel, a_raw)
        s_norm = _norm(steer)
        v_cmd = _scale(steer, config.cruise_speed_mps / s_norm) if s_norm > _EPS else _scale(r_hat, config.cruise_speed_mps)
    else:
        v_cmd = _scale(r_hat, config.cruise_speed_mps)
        a_raw = _sub(v_cmd, pursuer_vel)
    return InterceptCommand(v_cmd, _clamp_norm(a_raw, config.max_accel_mps2), closing, los_rate, rng)



