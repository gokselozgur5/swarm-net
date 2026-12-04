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


_DIRS_3D: Tuple[GridIdx, ...] = tuple(
    (dx, dy, dz)
    for dx in (-1, 0, 1)
    for dy in (-1, 0, 1)
    for dz in (-1, 0, 1)
    if (dx, dy, dz) != (0, 0, 0)
)


class AStarPlanner:
    """3D grid A* pathfinder avoiding spherical obstacles."""

    def __init__(self, config: Optional[AStarConfig] = None) -> None:
        self.config = config or AStarConfig()

    def _is_blocked(self, pos: Vec3, obstacles: List[SphereObstacle]) -> bool:
        if pos.z < self.config.min_z or pos.z > self.config.max_z:
            return True
        margin = self.config.safety_margin
        return any(pos.distance_to(o.center) <= o.radius + margin for o in obstacles)

    def plan(
        self, start: Vec3, goal: Vec3, obstacles: Optional[List[SphereObstacle]] = None
    ) -> Optional[List[Vec3]]:
        """Return collision-free 3D waypoints from start to goal, or None."""
        obs = obstacles or []
        if self._is_blocked(start, obs) or self._is_blocked(goal, obs):
            return None
        res = self.config.resolution
        start_idx, goal_idx = _to_grid(start, res), _to_grid(goal, res)
        open_heap: List[Tuple[float, GridIdx]] = [(0.0, start_idx)]
        came_from: Dict[GridIdx, GridIdx] = {}
        g_score: Dict[GridIdx, float] = {start_idx: 0.0}
        expansions = 0

        while open_heap and expansions < self.config.max_expansions:
            _, cur = heapq.heappop(open_heap)
            if cur == goal_idx:
                path = [goal]
                while cur in came_from:
                    cur = came_from[cur]
                    if cur != start_idx:
                        path.append(_to_world(cur, res))
                path.append(start)
                return list(reversed(path))
            expansions += 1
            for dx, dy, dz in _DIRS_3D:
                nxt = (cur[0] + dx, cur[1] + dy, cur[2] + dz)
                nxt_pos = _to_world(nxt, res)
                if self._is_blocked(nxt_pos, obs):
                    continue
                tentative_g = g_score[cur] + math.sqrt(dx * dx + dy * dy + dz * dz) * res
                if tentative_g < g_score.get(nxt, float("inf")):
                    came_from[nxt] = cur
                    g_score[nxt] = tentative_g
                    f = tentative_g + nxt_pos.distance_to(goal)
                    heapq.heappush(open_heap, (f, nxt))
        return None
