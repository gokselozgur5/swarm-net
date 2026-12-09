"""Deterministic invariant and boundary tests for 3D A* pathfinding."""

import pytest

from swarm_net.models import Vec3
from swarm_net.path_astar import AStarConfig, AStarPlanner, SphereObstacle


def _path_length(path: list[Vec3]) -> float:
    return sum(path[i].distance_to(path[i + 1]) for i in range(len(path) - 1))


def _assert_obstacle_free(
    planner: AStarPlanner, path: list[Vec3], obstacles: list[SphereObstacle]
) -> None:
    for i in range(len(path) - 1):
        assert not planner._segment_blocked(path[i], path[i + 1], obstacles)


def test_clear_path_endpoints_and_lower_bound() -> None:
    planner = AStarPlanner()
    start, goal = Vec3(0.0, 0.0, 10.0), Vec3(10.0, 4.0, 14.0)
    path = planner.plan(start, goal, obstacles=[])
    assert path is not None
    assert path[0] == start and path[-1] == goal
    assert _path_length(path) >= start.distance_to(goal) - 1e-9


def test_detour_around_obstacle_invariants() -> None:
    planner = AStarPlanner(AStarConfig(resolution=1.0, safety_margin=0.5))
    start, goal = Vec3(0.0, 0.0, 10.0), Vec3(10.0, 0.0, 10.0)
    obs = [SphereObstacle(center=Vec3(5.0, 0.0, 10.0), radius=2.0)]
    path = planner.plan(start, goal, obstacles=obs)
    assert path is not None
    assert path[0] == start and path[-1] == goal
    assert _path_length(path) > start.distance_to(goal)
    _assert_obstacle_free(planner, path, obs)
