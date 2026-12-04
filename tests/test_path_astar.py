"""Unit tests for 3D A* obstacle-aware path planner."""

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
