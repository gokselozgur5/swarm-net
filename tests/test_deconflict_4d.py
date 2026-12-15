"""Unit tests for 4D space-time trajectory deconfliction."""

import math
import pytest

from swarm_net.deconflict_4d import (
    Trajectory4D,
    Waypoint4D,
    apply_speed_hold,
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


def test_detect_conflicts_rejects_invalid_dt() -> None:
    traj = Trajectory4D(
        agent_id="a",
        waypoints=(Waypoint4D(0.0, 0.0, 10.0, 0.0), Waypoint4D(20.0, 0.0, 10.0, 10.0)),
    )
    for bad_dt in (math.nan, math.inf, -math.inf, 0.0, -0.5):
        with pytest.raises(ValueError, match="dt"):
            detect_conflicts([traj, traj], dt=bad_dt)


def test_deconflict_trajectories_rejects_invalid_step_and_delay_params() -> None:
    a = Trajectory4D(
        agent_id="a",
        waypoints=(Waypoint4D(0.0, 0.0, 10.0, 0.0), Waypoint4D(20.0, 0.0, 10.0, 10.0)),
        priority=10,
    )
    b = Trajectory4D(
        agent_id="b",
        waypoints=(Waypoint4D(0.0, 0.0, 10.0, 0.0), Waypoint4D(20.0, 0.0, 10.0, 10.0)),
        priority=1,
    )
    for bad_dt in (math.nan, math.inf, 0.0, -0.5):
        with pytest.raises(ValueError, match="dt"):
            deconflict_trajectories([a], dt=bad_dt)
    for bad_step in (math.nan, math.inf, -1.0, 0.0):
        with pytest.raises(ValueError, match="delay_step"):
            deconflict_trajectories([a, b], delay_step=bad_step)
    for bad_max in (-1.0, math.nan, math.inf):
        with pytest.raises(ValueError, match="max_delay"):
            deconflict_trajectories([a, b], max_delay=bad_max)
    with pytest.raises(ValueError, match="speed_scales"):
        deconflict_trajectories([a, b], speed_scales=())


def test_deconflict_continues_after_unresolvable_pair() -> None:
    a = Trajectory4D(
        agent_id="A",
        waypoints=(Waypoint4D(0.0, 0.0, 10.0, 0.0), Waypoint4D(0.0, 0.0, 10.0, 100.0)),
        priority=3,
    )
    b = Trajectory4D(
        agent_id="B",
        waypoints=(Waypoint4D(-50.0, 0.0, 10.0, 0.0), Waypoint4D(50.0, 0.0, 10.0, 10.0)),
        priority=2,
    )
    d = Trajectory4D(
        agent_id="D",
        waypoints=(Waypoint4D(1000.0, 0.0, 10.0, 0.0), Waypoint4D(1100.0, 0.0, 10.0, 10.0)),
        priority=1,
    )
    c = Trajectory4D(
        agent_id="C",
        waypoints=(Waypoint4D(1050.0, -50.0, 10.0, 0.0), Waypoint4D(1050.0, 50.0, 10.0, 10.0)),
        priority=0,
    )
    res = deconflict_trajectories([a, b, d, c], min_sep=5.0, max_delay=2.0)
    assert res.time_shifts["C"] == pytest.approx(1.0)
    assert res.speed_scales["C"] == pytest.approx(1.0)
    assert len(res.residual_conflicts) == 1
    assert {res.residual_conflicts[0].agent_a, res.residual_conflicts[0].agent_b} == {"A", "B"}


def test_shared_end_time_conflict_detected_with_non_binary_dt() -> None:
    a = Trajectory4D(
        agent_id="A",
        waypoints=(Waypoint4D(-20.0, 0.0, 0.0, 0.0), Waypoint4D(0.0, 0.0, 0.0, 0.3)),
    )
    b = Trajectory4D(
        agent_id="B",
        waypoints=(Waypoint4D(20.0, 0.0, 0.0, 0.0), Waypoint4D(0.0, 0.0, 0.0, 0.3)),
    )
    conflicts = detect_conflicts([a, b], min_sep=5.0, dt=0.1)
    assert len(conflicts) == 1
    assert conflicts[0].t == pytest.approx(0.3)
    assert conflicts[0].distance == pytest.approx(0.0)


def test_detect_conflicts_empty_waypoints() -> None:
    assert detect_conflicts([Trajectory4D("a", ())]) == []
    assert detect_conflicts([Trajectory4D("a", ()), Trajectory4D("b", ())]) == []


@pytest.mark.parametrize("bad_sep", [-1.0, float("nan"), float("inf")])
def test_detect_conflicts_rejects_invalid_min_sep(bad_sep: float) -> None:
    with pytest.raises(ValueError, match="min_sep"):
        detect_conflicts([], min_sep=bad_sep)


@pytest.mark.parametrize("bad_scale", [0.0, -0.5, float("nan"), float("inf")])
def test_apply_speed_hold_rejects_invalid_speed_scale(bad_scale: float) -> None:
    traj = Trajectory4D("a", (Waypoint4D(0.0, 0.0, 0.0, 0.0),))
    with pytest.raises(ValueError, match="speed_scale"):
        apply_speed_hold(traj, speed_scale=bad_scale)


@pytest.mark.parametrize("bad_delay", [float("nan"), float("inf")])
def test_apply_speed_hold_rejects_non_finite_delay(bad_delay: float) -> None:
    traj = Trajectory4D("a", (Waypoint4D(0.0, 0.0, 0.0, 0.0),))
    with pytest.raises(ValueError, match="delay"):
        apply_speed_hold(traj, delay=bad_delay)


def test_deconflict_trajectories_rejects_delay_past_maximum() -> None:
    common = dict(min_sep=1.0, dt=0.5, speed_scales=(1.0,))
    a = Trajectory4D(
        "a",
        (Waypoint4D(0.0, 0.0, 0.0, 0.0), Waypoint4D(0.0, 0.0, 0.0, 1.0)),
        priority=1,
    )
    b = Trajectory4D(
        "b",
        (Waypoint4D(0.0, 0.0, 0.0, 0.0), Waypoint4D(0.0, 0.0, 0.0, 1.0)),
        priority=0,
    )
    with pytest.raises(ValueError, match="delay must not pass the maximum"):
        deconflict_trajectories([a, b], delay_step=2.0, max_delay=1.9999999995, **common)
    res = deconflict_trajectories([a, b], delay_step=2.0, max_delay=2.0, **common)
    assert res.time_shifts["a"] == 0.0
    assert res.time_shifts["b"] == 2.0
    assert len(res.residual_conflicts) == 0
    res = deconflict_trajectories(
        [a, b], delay_step=2.0000000010000005, max_delay=2.0, **common
    )
    assert res.time_shifts["a"] == 0.0
    assert res.time_shifts["b"] == 0.0
    assert len(res.residual_conflicts) == 3
    res = deconflict_trajectories([a, b], delay_step=1.0, max_delay=2.0, **common)
    assert res.time_shifts["a"] == 0.0
    assert res.time_shifts["b"] == 2.0
    assert len(res.residual_conflicts) == 0
    b_far = Trajectory4D(
        "b",
        (Waypoint4D(100.0, 0.0, 0.0, 0.0), Waypoint4D(100.0, 0.0, 0.0, 1.0)),
        priority=0,
    )
    res = deconflict_trajectories(
        [a, b_far], delay_step=2.0, max_delay=1.9999999995, **common
    )
    assert res.time_shifts["a"] == 0.0
    assert res.time_shifts["b"] == 0.0
    assert len(res.residual_conflicts) == 0



