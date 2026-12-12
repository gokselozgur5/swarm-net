"""3D pairwise ORCA-style velocity-obstacle collision-free velocity clamping."""

from dataclasses import dataclass
import math
from typing import Dict, Iterable, List, Tuple

from swarm_net.models import Vec3


@dataclass(frozen=True)
class OrcaConfig:
    """Configuration for 3D ORCA pairwise velocity clamping."""

    agent_radius: float = 1.5
    time_horizon: float = 3.0
    max_speed: float = 12.0
    responsibility: float = 0.5


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)


def _add(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z)


def _scale(v: Vec3, s: float) -> Vec3:
    return Vec3(v.x * s, v.y * s, v.z * s)


def _dot(a: Vec3, b: Vec3) -> float:
    return a.x * b.x + a.y * b.y + a.z * b.z


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )


def _norm(v: Vec3) -> float:
    return math.sqrt(_dot(v, v))


def _clamp_speed(v: Vec3, max_speed: float) -> Vec3:
    if not math.isfinite(max_speed):
        raise ValueError("max_speed must be finite")
    if max_speed <= 0.0:
        return Vec3(0.0, 0.0, 0.0)
    speed = _norm(v)
    if speed <= max_speed or speed == 0.0:
        return v
    return _scale(v, max_speed / speed)


@dataclass(frozen=True)
class HalfPlane3D:
    """3D ORCA half-plane constraint: (v - point) . normal >= 0."""

    point: Vec3
    normal: Vec3


def _compute_orca_plane(
    pos_self: Vec3,
    vel_self: Vec3,
    pos_other: Vec3,
    vel_other: Vec3,
    cfg: OrcaConfig,
) -> HalfPlane3D:
    """Compute pairwise 3D ORCA half-plane for self relative to other."""
    rel_pos = _sub(pos_other, pos_self)
    rel_vel = _sub(vel_self, vel_other)
    dist_sq = _dot(rel_pos, rel_pos)
    comb_r = 2.0 * cfg.agent_radius
    comb_r_sq = comb_r * comb_r
    inv_tau = 1.0 / max(cfg.time_horizon, 1e-6)
    if dist_sq > comb_r_sq:
        w = _sub(rel_vel, _scale(rel_pos, inv_tau))
        w_sq = _dot(w, w)
        dot_product = _dot(w, rel_pos)
        if dot_product < 0.0 and dot_product * dot_product > comb_r_sq * w_sq:
            w_len = math.sqrt(w_sq)
            if 0.0 < w_len <= 1e-9:
                raise ValueError("w length must exceed 1e-9")
            unit_w = _scale(w, 1.0 / w_len) if w_len > 1e-9 else Vec3(1.0, 0.0, 0.0)
            normal = unit_w
            u = _scale(unit_w, comb_r * inv_tau - w_len)
        else:
            dist = math.sqrt(dist_sq)
            leg = math.sqrt(dist_sq - comb_r_sq)
            axis = _scale(rel_pos, 1.0 / dist)
            v_perp = _sub(rel_vel, _scale(axis, _dot(rel_vel, axis)))
            v_perp_len = _norm(v_perp)
            if v_perp_len > 1e-9:
                radial = _scale(v_perp, 1.0 / v_perp_len)
            else:
                ref = Vec3(0.0, 0.0, 1.0) if abs(axis.z) < 0.9 else Vec3(0.0, 1.0, 0.0)
                perp = _cross(axis, ref)
                radial = _scale(perp, 1.0 / _norm(perp))
            normal = _add(_scale(axis, -comb_r / dist), _scale(radial, leg / dist))
            u = _scale(normal, -_dot(rel_vel, normal))
    else:
        dist = math.sqrt(dist_sq)
        if 0.0 < dist <= 1e-9:
            raise ValueError("separation must exceed 1e-9")
        normal = _scale(rel_pos, -1.0 / dist) if dist > 1e-9 else Vec3(1.0, 0.0, 0.0)
        sep_speed = comb_r - dist
        u = _scale(normal, sep_speed - _dot(rel_vel, normal))
    point = _add(vel_self, _scale(u, cfg.responsibility))
    return HalfPlane3D(point=point, normal=normal)


def _require_finite_vec3(v: Vec3, label: str) -> None:
    if not (math.isfinite(v.x) and math.isfinite(v.y) and math.isfinite(v.z)):
        raise ValueError(f"{label} must have finite components")


def clamp_velocity_3d(
    pos_self: Vec3,
    vel_self: Vec3,
    pref_vel: Vec3,
    neighbors: Iterable[Tuple[Vec3, Vec3]],
    config: OrcaConfig | None = None,
) -> Vec3:
    """Clamp preferred 3D velocity against pairwise ORCA half-planes."""
    _require_finite_vec3(pos_self, "pos_self")
    _require_finite_vec3(vel_self, "vel_self")
    _require_finite_vec3(pref_vel, "pref_vel")
    cfg = config or OrcaConfig()
    v = _clamp_speed(pref_vel, cfg.max_speed)
    if not math.isfinite(cfg.agent_radius):
        raise ValueError("agent_radius must be finite")
    if not math.isfinite(cfg.responsibility):
        raise ValueError("responsibility must be finite")
    if not math.isfinite(cfg.time_horizon):
        raise ValueError("time_horizon must be finite")
    if cfg.time_horizon < 1e-6:
        raise ValueError("time_horizon must be at least 1e-6")
    for pos_other, vel_other in neighbors:
        _require_finite_vec3(pos_other, "pos_other")
        _require_finite_vec3(vel_other, "vel_other")
        plane = _compute_orca_plane(pos_self, vel_self, pos_other, vel_other, cfg)
        signed_dist = _dot(_sub(v, plane.point), plane.normal)
        if signed_dist < 0.0:
            v = _sub(v, _scale(plane.normal, signed_dist))
    return _clamp_speed(v, cfg.max_speed)


def resolve_swarm_velocities(
    positions: Dict[str, Vec3],
    velocities: Dict[str, Vec3],
    preferred: Dict[str, Vec3],
    config: OrcaConfig | None = None,
) -> Dict[str, Vec3]:
    """Compute collision-free 3D velocities for every agent in the swarm."""
    cfg = config or OrcaConfig()
    resolved: Dict[str, Vec3] = {}
    for agent_id, pos in positions.items():
        vel = velocities.get(agent_id, Vec3(0.0, 0.0, 0.0))
        pref = preferred.get(agent_id, vel)
        neighbors: List[Tuple[Vec3, Vec3]] = [
            (other_pos, velocities.get(other_id, Vec3(0.0, 0.0, 0.0)))
            for other_id, other_pos in positions.items()
            if other_id != agent_id
        ]
        resolved[agent_id] = clamp_velocity_3d(pos, vel, pref, neighbors, cfg)
    return resolved
