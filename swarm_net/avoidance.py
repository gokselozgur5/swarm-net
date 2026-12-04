"""Decentralized collision avoidance using separation/repulsion vectors."""

from dataclasses import dataclass
import math
from typing import Iterable

from swarm_net.models import DroneState, Vec3


@dataclass(frozen=True)
class AvoidanceConfig:
    """Tuning parameters for decentralized separation."""

    safe_distance: float = 5.0
    repulsion_gain: float = 1.5
    max_force: float = 10.0
    epsilon: float = 1e-6


def _sub(a: Vec3, b: Vec3) -> Vec3:
    """Return vector difference a - b."""
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)


def _add(a: Vec3, b: Vec3) -> Vec3:
    """Return vector sum a + b."""
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z)


def _scale(v: Vec3, factor: float) -> Vec3:
    """Scale vector v by scalar factor."""
    return Vec3(v.x * factor, v.y * factor, v.z * factor)


def _magnitude(v: Vec3) -> float:
    """Return Euclidean norm of vector v."""
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def _clamp(v: Vec3, max_norm: float) -> Vec3:
    """Clamp vector magnitude to max_norm."""
    norm = _magnitude(v)
    if norm <= max_norm or norm == 0.0:
        return v
    return _scale(v, max_norm / norm)
