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
