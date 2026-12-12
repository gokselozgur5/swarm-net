"""3D ORCA half-plane step. Same math as the Rust orca_step."""

from dataclasses import dataclass
import math

from swarm_net.models import Vec3


@dataclass(frozen=True)
class AgentState:
    """Kinematic state for one ORCA agent."""

    pos: Vec3
    vel: Vec3
    pref_vel: Vec3
    radius: float
    max_speed: float


def _add(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z)


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)


def _scale(a: Vec3, factor: float) -> Vec3:
    return Vec3(a.x * factor, a.y * factor, a.z * factor)


def _dot(a: Vec3, b: Vec3) -> float:
    return a.x * b.x + a.y * b.y + a.z * b.z


def _norm(a: Vec3) -> float:
    return math.sqrt(_dot(a, a))


def _clamp_norm(a: Vec3, max_norm: float) -> Vec3:
    if max_norm <= 0.0:
        return Vec3(0.0, 0.0, 0.0)
    length = _norm(a)
    if length > max_norm and length > 1e-12:
        return _scale(a, max_norm / length)
    return a


def _cut_plane(
    rel_pos: Vec3, rel_vel: Vec3, direction: Vec3, min_sep: float, inv_t: float
) -> tuple[Vec3, Vec3]:
    w = _sub(rel_vel, _scale(rel_pos, inv_t))
    w_len = _norm(w)
    normal = _scale(w, 1.0 / w_len) if w_len > 1e-12 else _scale(direction, -1.0)
    return normal, _scale(normal, min_sep * inv_t - w_len)


def _finite_vec(value: Vec3) -> bool:
    return math.isfinite(value.x) and math.isfinite(value.y) and math.isfinite(value.z)


def orca_step(agent: AgentState, neighbors: list[AgentState], horizon: float) -> Vec3:
    """Return a collision-avoiding velocity for one agent."""
    if not math.isfinite(agent.max_speed) or agent.max_speed <= 0.0:
        return Vec3(0.0, 0.0, 0.0)
    if not math.isfinite(agent.radius) or agent.radius < 0.0:
        return _clamp_norm(agent.pref_vel, agent.max_speed)
    if not _finite_vec(agent.pos) or not _finite_vec(agent.vel) or not _finite_vec(agent.pref_vel):
        return Vec3(0.0, 0.0, 0.0)
    tau = max(horizon, 1e-3) if math.isfinite(horizon) else 1e-3
    planes: list[tuple[Vec3, Vec3]] = []
    for neighbor in neighbors:
        if (
            not math.isfinite(neighbor.radius)
            or neighbor.radius < 0.0
            or not _finite_vec(neighbor.pos)
            or not _finite_vec(neighbor.vel)
        ):
            continue
        rel_pos = _sub(neighbor.pos, agent.pos)
        dist_sq = _dot(rel_pos, rel_pos)
        min_sep = agent.radius + neighbor.radius
        if dist_sq < 1e-18:
            dist = 0.0
            direction = Vec3(1.0, 0.0, 0.0)
        else:
            dist = math.sqrt(dist_sq)
            direction = _scale(rel_pos, 1.0 / dist)
        rel_vel = _sub(agent.vel, neighbor.vel)
        if dist > min_sep:
            inv_tau = 1.0 / tau
            closing = _sub(rel_vel, _scale(rel_pos, inv_tau))
            dot = _dot(closing, rel_pos)
            if dot < 0.0 and dot * dot > min_sep * min_sep * _dot(closing, closing):
                normal, effort = _cut_plane(rel_pos, rel_vel, direction, min_sep, inv_tau)
            else:
                perp = _sub(rel_vel, _scale(direction, _dot(rel_vel, direction)))
                perp_len = _norm(perp)
                if perp_len > 1e-12:
                    normal = _sub(
                        _scale(perp, math.sqrt(dist_sq - min_sep * min_sep) / (dist * perp_len)),
                        _scale(direction, min_sep / dist),
                    )
                    effort = _scale(normal, -_dot(rel_vel, normal))
                else:
                    normal = _scale(direction, -1.0)
                    effort = _scale(normal, _dot(rel_vel, direction) - (dist - min_sep) * inv_tau)
        else:
            normal, effort = _cut_plane(rel_pos, rel_vel, direction, min_sep, 1.0 / min(tau, 0.1))
        still = neighbor.vel == Vec3(0.0, 0.0, 0.0) and neighbor.pref_vel == Vec3(0.0, 0.0, 0.0)
        planes.append((_add(agent.vel, _scale(effort, 1.0 if still else 0.5)), normal))
    velocity = agent.pref_vel
    for _ in range(4):
        for point, normal in planes:
            signed = _dot(_sub(velocity, point), normal)
            if signed < 0.0:
                velocity = _sub(velocity, _scale(normal, signed))
    return _clamp_norm(velocity, agent.max_speed)
