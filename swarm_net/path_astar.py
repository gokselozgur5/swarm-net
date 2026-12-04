"""3D A* obstacle-aware path planner for UAV navigation."""

from dataclasses import dataclass
import heapq
import math
from typing import Dict, List, Optional, Tuple

from swarm_net.models import Vec3

GridIdx = Tuple[int, int, int]


@dataclass(frozen=True)
class SphereObstacle:
    """Spherical 3D obstacle with safety margin."""

    center: Vec3
    radius: float


@dataclass(frozen=True)
class AStarConfig:
    """Configuration for 3D voxel A* pathfinding."""

    resolution: float = 1.0
    safety_margin: float = 0.5
    max_expansions: int = 20000
    min_z: float = 0.0
    max_z: float = 200.0


def _to_grid(pos: Vec3, res: float) -> GridIdx:
    return (round(pos.x / res), round(pos.y / res), round(pos.z / res))


def _to_world(idx: GridIdx, res: float) -> Vec3:
    return Vec3(idx[0] * res, idx[1] * res, idx[2] * res)
