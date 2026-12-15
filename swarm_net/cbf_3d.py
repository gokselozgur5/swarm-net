"""3D Control Barrier Function (CBF) safety filter for UAV swarms."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Tuple

Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class Obstacle3D:
    """Spherical 3D obstacle with center and safety radius."""

    center: Vec3
    radius: float


@dataclass(frozen=True)
class CBFConfig:
    """Configuration for 3D Control Barrier Function constraints."""

    alpha: float = 2.0
    min_separation: float = 2.0
    min_altitude: float = 0.5
    max_altitude: float = 120.0
    max_speed: float = 15.0
    iterations: int = 8


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _norm_sq(v: Vec3) -> float:
    return _dot(v, v)


def project_halfspace(u: Vec3, normal: Vec3, rhs: float) -> Vec3:
    """Project velocity u onto half-space dot(normal, v) >= rhs."""
    margin = _dot(normal, u) - rhs
    if margin >= 0.0:
        return u
    n_sq = _norm_sq(normal)
    if 0.0 < n_sq <= 1e-12:
        raise ValueError("normal length squared must exceed 1e-12")
    if n_sq <= 1e-12:
        return u
    scale = margin / n_sq
    return (u[0] - scale * normal[0], u[1] - scale * normal[1], u[2] - scale * normal[2])


def clamp_speed(v: Vec3, max_speed: float) -> Vec3:
    """Clamp 3D velocity vector magnitude to max_speed."""
    if not math.isfinite(max_speed):
        raise ValueError("max_speed must be finite")
    if max_speed <= 0.0:
        return (0.0, 0.0, 0.0)
    spd = math.sqrt(_norm_sq(v))
    if max_speed < spd <= 1e-12:
        raise ValueError("speed above max_speed must exceed 1e-12")
    if spd <= max_speed or spd <= 1e-12:
        return v
    scale = max_speed / spd
    return (v[0] * scale, v[1] * scale, v[2] * scale)


def _is_feasible(
    u: Vec3,
    constraints: list[tuple[Vec3, float]],
    tol: float = 1e-6,
) -> bool:
    """Return True if u satisfies every half-space constraint within tol."""
    return all(_dot(normal, u) >= rhs - tol for normal, rhs in constraints)


class CBFSafetyFilter:
    """Projects nominal 3D velocity onto safe CBF half-spaces."""

    def __init__(self, config: CBFConfig | None = None) -> None:
        self.config = config or CBFConfig()

    def filter_velocity(
        self,
        pos: Vec3,
        u_nom: Vec3,
        obstacles: list[Obstacle3D] | None = None,
        neighbors: list[Vec3] | None = None,
    ) -> Vec3:
        """Return minimally modified safe 3D velocity."""
        if not all(math.isfinite(x) for x in pos) or not all(math.isfinite(x) for x in u_nom):
            raise ValueError("pos and u_nom must contain finite values")
        u = u_nom
        cfg = self.config
        alt_rhs = -cfg.alpha * (pos[2] - cfg.min_altitude)
        if alt_rhs - 1e-6 <= u[2] < alt_rhs:
            raise ValueError("altitude rate must reach the barrier")
        ceil_rhs = -cfg.alpha * (cfg.max_altitude - pos[2])
        if ceil_rhs - 1e-6 <= -u[2] < ceil_rhs:
            raise ValueError("ceiling rate must reach the barrier")
        for nbr in neighbors or []:
            diff = _sub(pos, nbr)
            h = _norm_sq(diff) - cfg.min_separation * cfg.min_separation
            normal = (2.0 * diff[0], 2.0 * diff[1], 2.0 * diff[2])
            sep_rhs = -cfg.alpha * h
            sep_dot = _dot(normal, u)
            if sep_rhs - 1e-6 <= sep_dot < sep_rhs:
                raise ValueError("separation rate must reach the barrier")
        for obs in obstacles or []:
            diff = _sub(pos, obs.center)
            h = _norm_sq(diff) - obs.radius * obs.radius
            normal = (2.0 * diff[0], 2.0 * diff[1], 2.0 * diff[2])
            obs_rhs = -cfg.alpha * h
            obs_dot = _dot(normal, u)
            if obs_rhs - 1e-6 <= obs_dot < obs_rhs:
                raise ValueError("obstacle rate must reach the barrier")
        constraints: list[tuple[Vec3, float]] = []
        for obs in obstacles or []:
            diff = _sub(pos, obs.center)
            h = _norm_sq(diff) - obs.radius * obs.radius
            constraints.append(((2.0 * diff[0], 2.0 * diff[1], 2.0 * diff[2]), -cfg.alpha * h))
        for nbr in neighbors or []:
            diff = _sub(pos, nbr)
            h = _norm_sq(diff) - cfg.min_separation * cfg.min_separation
            constraints.append(((2.0 * diff[0], 2.0 * diff[1], 2.0 * diff[2]), -cfg.alpha * h))
        constraints.append(((0.0, 0.0, 1.0), -cfg.alpha * (pos[2] - cfg.min_altitude)))
        constraints.append(((0.0, 0.0, -1.0), -cfg.alpha * (cfg.max_altitude - pos[2])))

        max_iters = max(cfg.iterations, 1024)
        for _ in range(max_iters):
            if _is_feasible(u, constraints):
                break
            for normal, rhs in constraints:
                u = project_halfspace(u, normal, rhs)

        u = clamp_speed(u, cfg.max_speed)
        if not _is_feasible(u, constraints) and _is_feasible((0.0, 0.0, 0.0), constraints):
            return (0.0, 0.0, 0.0)
        return u
