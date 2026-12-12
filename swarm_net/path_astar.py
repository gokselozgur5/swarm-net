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

    def __post_init__(self) -> None:
        if not self.center.is_finite():
            raise ValueError(f"center must be finite, got {self.center}")
        if not math.isfinite(self.radius):
            raise ValueError(f"radius must be finite, got {self.radius}")


@dataclass(frozen=True)
class AStarConfig:
    """Configuration for 3D voxel A* pathfinding."""

    resolution: float = 1.0
    safety_margin: float = 0.5
    max_expansions: int = 20000
    min_z: float = 0.0
    max_z: float = 200.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError(
                f"resolution must be finite and positive, got {self.resolution}"
            )
        if not math.isfinite(self.min_z):
            raise ValueError(f"min_z must be finite, got {self.min_z}")
        if not math.isfinite(self.max_z):
            raise ValueError(f"max_z must be finite, got {self.max_z}")
        if not math.isfinite(self.safety_margin):
            raise ValueError(
                f"safety_margin must be finite, got {self.safety_margin}"
            )
        if not math.isfinite(self.max_expansions):
            raise ValueError(
                f"max_expansions must be finite, got {self.max_expansions}"
            )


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

    def _segment_blocked(self, a: Vec3, b: Vec3, obs: List[SphereObstacle]) -> bool:
        dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
        len_sq, margin = dx * dx + dy * dy + dz * dz, self.config.safety_margin
        for o in obs:
            t = 0.0 if len_sq == 0.0 else max(
                0.0, min(1.0, ((o.center.x - a.x) * dx + (o.center.y - a.y) * dy + (o.center.z - a.z) * dz) / len_sq)
            )
            if Vec3(a.x + t * dx, a.y + t * dy, a.z + t * dz).distance_to(o.center) <= o.radius + margin:
                return True
        return False

    def _nearest_free_cell(self, pos: Vec3, obs: List[SphereObstacle]) -> Optional[GridIdx]:
        res = self.config.resolution
        bx, by, bz = _to_grid(pos, res)
        cells = [(bx, by, bz)] + [(bx + dx, by + dy, bz + dz) for dx, dy, dz in _DIRS_3D]
        cells.sort(key=lambda idx: _to_world(idx, res).distance_to(pos))
        for idx in cells:
            pt = _to_world(idx, res)
            if not self._is_blocked(pt, obs) and not self._segment_blocked(pos, pt, obs):
                return idx
        return None

    def plan(
        self, start: Vec3, goal: Vec3, obstacles: Optional[List[SphereObstacle]] = None
    ) -> Optional[List[Vec3]]:
        """Return collision-free 3D waypoints from start to goal, or None."""
        if not start.is_finite():
            raise ValueError(f"start must be finite, got {start}")
        if not goal.is_finite():
            raise ValueError(f"goal must be finite, got {goal}")
        obs = obstacles or []
        if self._is_blocked(start, obs) or self._is_blocked(goal, obs):
            return None
        if not self._segment_blocked(start, goal, obs):
            return [start, goal]
        res = self.config.resolution
        start_idx = self._nearest_free_cell(start, obs)
        goal_idx = self._nearest_free_cell(goal, obs)
        if start_idx is None or goal_idx is None:
            return None
        open_heap: List[Tuple[float, GridIdx]] = [(0.0, start_idx)]
        came_from: Dict[GridIdx, GridIdx] = {}
        g_score: Dict[GridIdx, float] = {start_idx: 0.0}
        expansions = 0

        while open_heap and expansions < self.config.max_expansions:
            _, cur = heapq.heappop(open_heap)
            if cur == goal_idx:
                path = [goal]
                goal_pos = _to_world(cur, res)
                if goal_pos != goal:
                    path.append(goal_pos)
                while cur in came_from:
                    cur = came_from[cur]
                    pt = _to_world(cur, res)
                    if pt != start and pt != path[-1]:
                        path.append(pt)
                if path[-1] != start:
                    path.append(start)
                return list(reversed(path))
            expansions += 1
            cur_pos = _to_world(cur, res)
            for dx, dy, dz in _DIRS_3D:
                nxt = (cur[0] + dx, cur[1] + dy, cur[2] + dz)
                nxt_pos = _to_world(nxt, res)
                if self._is_blocked(nxt_pos, obs) or self._segment_blocked(cur_pos, nxt_pos, obs):
                    continue
                tentative_g = g_score[cur] + math.sqrt(dx * dx + dy * dy + dz * dz) * res
                if tentative_g < g_score.get(nxt, float("inf")):
                    came_from[nxt] = cur
                    g_score[nxt] = tentative_g
                    f = tentative_g + nxt_pos.distance_to(goal)
                    heapq.heappush(open_heap, (f, nxt))
        return None
