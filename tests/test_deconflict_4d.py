"""Unit tests for 4D space-time trajectory deconfliction."""

from swarm_net.deconflict_4d import (
    Trajectory4D,
    Waypoint4D,
    deconflict_trajectories,
    detect_conflicts,
    interpolate_position,
)


def test_interpolate_position_bounds() -> None:
    traj = Trajectory4D(
        agent_id="uav-1",
        waypoints=(
            Waypoint4D(0.0, 0.0, 10.0, 0.0),
            Waypoint4D(10.0, 0.0, 10.0, 10.0),
        ),
    )
    assert interpolate_position(traj, -1.0) is None
    assert interpolate_position(traj, 5.0) == (5.0, 0.0, 10.0)
    assert interpolate_position(traj, 11.0) is None


def test_detect_conflicts_head_on() -> None:
    a = Trajectory4D(
        agent_id="a",
        waypoints=(Waypoint4D(0.0, 0.0, 10.0, 0.0), Waypoint4D(20.0, 0.0, 10.0, 10.0)),
        priority=10,
    )
    b = Trajectory4D(
        agent_id="b",
        waypoints=(Waypoint4D(20.0, 0.0, 10.0, 0.0), Waypoint4D(0.0, 0.0, 10.0, 10.0)),
        priority=1,
    )
    conflicts = detect_conflicts([a, b], min_sep=5.0, dt=0.5)
    assert len(conflicts) > 0
    assert conflicts[0].distance < 5.0


def test_deconflict_trajectories_resolves_crossing() -> None:
    a = Trajectory4D(
        agent_id="alpha",
        waypoints=(Waypoint4D(0.0, 0.0, 10.0, 0.0), Waypoint4D(20.0, 0.0, 10.0, 10.0)),
        priority=10,
    )
    b = Trajectory4D(
        agent_id="bravo",
        waypoints=(Waypoint4D(10.0, -10.0, 10.0, 0.0), Waypoint4D(10.0, 10.0, 10.0, 10.0)),
        priority=1,
    )
    res = deconflict_trajectories([a, b], min_sep=5.0, dt=0.5)
    assert res.residual_conflicts == ()
    assert res.time_shifts["alpha"] == 0.0
    assert res.speed_scales["alpha"] == 1.0
    assert res.time_shifts["bravo"] > 0.0 or res.speed_scales["bravo"] != 1.0
