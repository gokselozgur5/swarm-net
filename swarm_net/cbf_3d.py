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
    if n_sq <= 1e-12:
        return u
    scale = margin / n_sq
    return (u[0] - scale * normal[0], u[1] - scale * normal[1], u[2] - scale * normal[2])
