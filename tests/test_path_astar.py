"""Unit tests for 3D A* obstacle-aware path planner."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.path_astar import AStarConfig, AStarPlanner, SphereObstacle


def test_direct_path_without_obstacles() -> None:
    planner = AStarPlanner(AStarConfig(resolution=1.0, safety_margin=0.5))
    path = planner.plan(Vec3(0.0, 0.0, 10.0), Vec3(3.0, 0.0, 10.0))
    assert path is not None
    assert path[0] == Vec3(0.0, 0.0, 10.0)
    assert path[-1] == Vec3(3.0, 0.0, 10.0)


def test_avoids_spherical_obstacle() -> None:
    planner = AStarPlanner(AStarConfig(resolution=1.0, safety_margin=0.5))
    obs = [SphereObstacle(center=Vec3(5.0, 0.0, 10.0), radius=2.0)]
    path = planner.plan(Vec3(0.0, 0.0, 10.0), Vec3(10.0, 0.0, 10.0), obs)
    assert path is not None
    assert len(path) >= 3
    for pt in path:
        assert pt.distance_to(obs[0].center) > obs[0].radius + 0.5


def test_blocked_start_or_goal_returns_none() -> None:
    planner = AStarPlanner(AStarConfig(resolution=1.0, safety_margin=0.5))
    obs = [SphereObstacle(center=Vec3(0.0, 0.0, 10.0), radius=1.0)]
    assert planner.plan(Vec3(0.0, 0.0, 10.0), Vec3(5.0, 0.0, 10.0), obs) is None
    assert planner.plan(Vec3(5.0, 0.0, 10.0), Vec3(0.0, 0.0, 10.0), obs) is None


def test_altitude_bounds_enforced() -> None:
    planner = AStarPlanner(AStarConfig(min_z=5.0, max_z=50.0))
    assert planner.plan(Vec3(0.0, 0.0, 2.0), Vec3(3.0, 0.0, 10.0)) is None
    assert planner.plan(Vec3(0.0, 0.0, 10.0), Vec3(3.0, 0.0, 60.0)) is None


def _seg_dist(a: Vec3, b: Vec3, p: Vec3) -> float:
    dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
    len_sq = dx * dx + dy * dy + dz * dz
    if len_sq == 0.0:
        return a.distance_to(p)
    t = max(0.0, min(1.0, ((p.x - a.x) * dx + (p.y - a.y) * dy + (p.z - a.z) * dz) / len_sq))
    return Vec3(a.x + t * dx, a.y + t * dy, a.z + t * dz).distance_to(p)


def test_diagonal_segment_avoids_voxel_center_obstacle() -> None:
    planner = AStarPlanner()
    obs = [SphereObstacle(Vec3(2.5, 2.5, 12.5), 0.3)]
    path = planner.plan(Vec3(0.0, 0.0, 10.0), Vec3(5.0, 5.0, 15.0), obs)
    assert path is not None
    for a, b in zip(path, path[1:]):
        assert _seg_dist(a, b, obs[0].center) > obs[0].radius + planner.config.safety_margin


def test_coarse_resolution_segment_avoids_obstacle() -> None:
    planner = AStarPlanner(AStarConfig(resolution=5.0))
    obs = [SphereObstacle(Vec3(2.5, 2.5, 10.0), 3.0)]
    path = planner.plan(Vec3(0.0, 0.0, 10.0), Vec3(5.0, 5.0, 10.0), obs)
    assert path is not None
    for a, b in zip(path, path[1:]):
        assert _seg_dist(a, b, obs[0].center) > obs[0].radius + planner.config.safety_margin


def test_free_goal_with_blocked_rounded_cell_is_reachable() -> None:
    planner = AStarPlanner()
    obs = [SphereObstacle(Vec3(2.5, 0.0, 10.0), 0.3)]
    goal = Vec3(3.4, 0.0, 10.0)
    path = planner.plan(Vec3(0.0, 0.0, 10.0), goal, obs)
    assert path is not None
    assert path[-1] == goal
    for a, b in zip(path, path[1:]):
        assert _seg_dist(a, b, obs[0].center) > obs[0].radius + planner.config.safety_margin


@pytest.mark.parametrize("bad_res", [0.0, -1.0, math.nan, math.inf, -math.inf])
def test_astar_config_rejects_non_positive_or_non_finite_resolution(bad_res: float) -> None:
    with pytest.raises(ValueError, match="resolution"):
        AStarConfig(resolution=bad_res)


def test_nan_max_z_rejected_and_low_cap_blocks_start() -> None:
    with pytest.raises(ValueError):
        AStarConfig(max_z=float("nan"))
    planner = AStarPlanner(AStarConfig(max_z=1.0))
    assert planner.plan(Vec3(0.0, 0.0, 5.0), Vec3(1.0, 0.0, 5.0)) is None


def test_nan_min_z_rejected_and_floor_blocks_start() -> None:
    with pytest.raises(ValueError):
        AStarConfig(min_z=float("nan"))
    blocked = AStarPlanner(AStarConfig(min_z=1.0))
    assert blocked.plan(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)) is None
    open_floor = AStarPlanner(AStarConfig(min_z=0.0))
    path = open_floor.plan(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0))
    assert path is not None and len(path) == 2


def test_nan_safety_margin_rejected_and_zero_margin_still_routes() -> None:
    with pytest.raises(ValueError):
        AStarConfig(safety_margin=float("nan"))
    obstacle = SphereObstacle(Vec3(0.5, 0.0, 0.0), 0.4)
    planner = AStarPlanner(AStarConfig(safety_margin=0.0))
    path = planner.plan(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), [obstacle])
    assert path is not None and len(path) == 4


def test_nan_max_expansions_rejected_and_finite_cap_still_routes() -> None:
    with pytest.raises(ValueError):
        AStarConfig(max_expansions=float("nan"))
    obstacle = SphereObstacle(Vec3(0.5, 0.0, 0.0), 0.4)
    start, goal = Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)
    routed = AStarPlanner(AStarConfig(safety_margin=0.0, max_expansions=20000))
    path = routed.plan(start, goal, [obstacle])
    assert path is not None and len(path) == 4
    capped = AStarPlanner(AStarConfig(safety_margin=0.0, max_expansions=1))
    assert capped.plan(start, goal, [obstacle]) is None


def test_nan_radius_rejected_and_finite_radius_still_routes() -> None:
    with pytest.raises(ValueError):
        SphereObstacle(Vec3(0.5, 0.0, 0.0), float("nan"))
    start, goal = Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)
    planner = AStarPlanner(AStarConfig(safety_margin=0.0, max_expansions=20000))
    blocked = SphereObstacle(Vec3(0.5, 0.0, 0.0), 0.4)
    path = planner.plan(start, goal, [blocked])
    assert path is not None and len(path) == 4
    point = SphereObstacle(Vec3(0.5, 0.0, 0.0), 0.0)
    direct = planner.plan(start, goal, [point])
    assert direct is not None and len(direct) == 3


def test_nan_start_rejected_and_finite_start_still_routes() -> None:
    planner = AStarPlanner()
    with pytest.raises(ValueError):
        planner.plan(Vec3(float("nan"), 0.0, 0.0), Vec3(1.0, 0.0, 0.0))
    path = planner.plan(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0))
    assert path == [Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)]


def test_nan_goal_rejected_and_finite_goal_still_routes() -> None:
    planner = AStarPlanner()
    with pytest.raises(ValueError):
        planner.plan(Vec3(0.0, 0.0, 0.0), Vec3(float("nan"), 0.0, 0.0))
    path = planner.plan(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0))
    assert path == [Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)]


def test_nan_center_rejected_and_finite_center_still_routes() -> None:
    with pytest.raises(ValueError):
        SphereObstacle(Vec3(float("nan"), 0.0, 0.0), 0.4)
    start, goal = Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)
    planner = AStarPlanner(AStarConfig(safety_margin=0.0, max_expansions=20000))
    blocked = SphereObstacle(Vec3(0.5, 0.0, 0.0), 0.4)
    path = planner.plan(start, goal, [blocked])
    assert path is not None and len(path) == 4
