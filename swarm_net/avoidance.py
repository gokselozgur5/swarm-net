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
    if not math.isfinite(max_norm):
        raise ValueError("max_norm must be finite")
    norm = _magnitude(v)
    if norm <= max_norm or norm == 0.0:
        return v
    return _scale(v, max_norm / norm)


def compute_pairwise_repulsion(
    origin: Vec3,
    neighbor: Vec3,
    config: AvoidanceConfig = AvoidanceConfig(),
    fallback_sign: float = 1.0,
) -> Vec3:
    """Compute repulsion vector pushing origin away from a single neighbor."""
    diff = _sub(origin, neighbor)
    dist = _magnitude(diff)
    if not math.isfinite(config.safe_distance):
        raise ValueError("safe_distance must be finite")
    if not math.isfinite(dist) or dist >= config.safe_distance:
        return Vec3(0.0, 0.0, 0.0)
    if dist < config.epsilon:
        if not math.isfinite(config.max_force):
            raise ValueError("max_force must be finite")
        if not math.isfinite(fallback_sign):
            raise ValueError("fallback_sign must be finite")
        return Vec3(fallback_sign * config.max_force, 0.0, 0.0)
    if not math.isfinite(config.repulsion_gain):
        raise ValueError("repulsion_gain must be finite")
    strength = config.repulsion_gain * (config.safe_distance - dist)
    unit_dir = _scale(diff, 1.0 / dist)
    return _scale(unit_dir, strength)


def compute_separation_vector(
    self_drone: DroneState,
    neighbors: Iterable[DroneState],
    config: AvoidanceConfig = AvoidanceConfig(),
) -> Vec3:
    """Aggregate clamped separation vector from alive nearby neighbors."""
    total = Vec3(0.0, 0.0, 0.0)
    for other in neighbors:
        if other.drone_id == self_drone.drone_id or not other.alive:
            continue
        fallback_sign = 1.0 if self_drone.drone_id < other.drone_id else -1.0
        repulsion = compute_pairwise_repulsion(
            self_drone.position, other.position, config, fallback_sign=fallback_sign
        )
        total = _add(total, repulsion)
    return _clamp(total, config.max_force)
