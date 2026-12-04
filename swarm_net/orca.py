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


def _norm(v: Vec3) -> float:
    return math.sqrt(_dot(v, v))


def _clamp_speed(v: Vec3, max_speed: float) -> Vec3:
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
    inv_tau = 1.0 / max(cfg.time_horizon, 1e-6)
    if dist_sq > comb_r * comb_r:
        w = _sub(rel_vel, _scale(rel_pos, inv_tau))
        w_len = _norm(w)
        unit_w = _scale(w, 1.0 / w_len) if w_len > 1e-9 else Vec3(1.0, 0.0, 0.0)
        u = _scale(unit_w, comb_r * inv_tau - w_len)
        normal = unit_w
    else:
        dist = math.sqrt(dist_sq)
        normal = _scale(rel_pos, -1.0 / dist) if dist > 1e-9 else Vec3(1.0, 0.0, 0.0)
        u = _scale(normal, (comb_r - dist) * 2.0)
    point = _add(vel_self, _scale(u, cfg.responsibility))
    return HalfPlane3D(point=point, normal=normal)


def clamp_velocity_3d(
    pos_self: Vec3,
    vel_self: Vec3,
    pref_vel: Vec3,
    neighbors: Iterable[Tuple[Vec3, Vec3]],
    config: OrcaConfig | None = None,
) -> Vec3:
    """Clamp preferred 3D velocity against pairwise ORCA half-planes."""
    cfg = config or OrcaConfig()
    v = _clamp_speed(pref_vel, cfg.max_speed)
    for pos_other, vel_other in neighbors:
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
