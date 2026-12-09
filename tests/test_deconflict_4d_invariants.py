"""Deterministic spatiotemporal invariant and boundary tests for 4D deconfliction."""

from __future__ import annotations

import math

import pytest

from swarm_net.deconflict_4d import (
    Trajectory4D,
    Waypoint4D,
    apply_speed_hold,
    deconflict_trajectories,
    detect_conflicts,
)


def _line(agent_id: str, x0: float, y0: float, x1: float, y1: float, t0: float = 0.0, t1: float = 10.0, priority: int = 0) -> Trajectory4D:
    return Trajectory4D(
        agent_id=agent_id,
        waypoints=(Waypoint4D(x0, y0, 0.0, t0), Waypoint4D(x1, y1, 0.0, t1)),
        priority=priority,
    )


def test_well_separated_trajectories_conflict_free() -> None:
    trajs = [
        _line("a1", 0.0, 0.0, 20.0, 0.0),
        _line("a2", 0.0, 15.0, 20.0, 15.0),
    ]
    assert detect_conflicts(trajs, min_sep=5.0, dt=0.5) == []
    res = deconflict_trajectories(trajs, min_sep=5.0, dt=0.5)
    assert res.residual_conflicts == ()
    assert res.time_shifts == {"a1": 0.0, "a2": 0.0}
    assert res.speed_scales == {"a1": 1.0, "a2": 1.0}


def test_time_disjoint_trajectories_conflict_free() -> None:
    trajs = [
        _line("a1", 0.0, 0.0, 10.0, 0.0, t0=0.0, t1=5.0),
        _line("a2", 0.0, 0.0, 10.0, 0.0, t0=10.0, t1=15.0),
    ]
    assert detect_conflicts(trajs, min_sep=5.0, dt=0.5) == []
    res = deconflict_trajectories(trajs, min_sep=5.0, dt=0.5)
    assert res.residual_conflicts == ()


def test_crossing_trajectories_detected_and_resolved() -> None:
    trajs = [
        _line("a1", 0.0, 0.0, 20.0, 0.0, t0=0.0, t1=10.0, priority=10),
        _line("a2", 10.0, -10.0, 10.0, 10.0, t0=0.0, t1=10.0, priority=0),
    ]
    conflicts = detect_conflicts(trajs, min_sep=5.0, dt=0.5)
    assert len(conflicts) > 0
    res = deconflict_trajectories(trajs, min_sep=5.0, dt=0.5)
    assert res.residual_conflicts == ()
    assert res.time_shifts["a1"] == 0.0
    assert res.speed_scales["a1"] == 1.0


def test_empty_trajectory_guard() -> None:
    empty = Trajectory4D(agent_id="empty", waypoints=())
    assert detect_conflicts([]) == []
    assert detect_conflicts([empty]) == []
    assert apply_speed_hold(empty, delay=2.0, speed_scale=0.5) == empty
    res = deconflict_trajectories([empty])
    assert res.residual_conflicts == ()


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_non_finite_parameters_rejected(bad: float) -> None:
    traj = _line("a1", 0.0, 0.0, 10.0, 0.0)
    with pytest.raises(ValueError):
        detect_conflicts([traj], dt=bad)
    with pytest.raises(ValueError):
        detect_conflicts([traj], min_sep=bad)
    with pytest.raises(ValueError):
        apply_speed_hold(traj, delay=bad)
    with pytest.raises(ValueError):
        apply_speed_hold(traj, speed_scale=bad)
    with pytest.raises(ValueError):
        deconflict_trajectories([traj], dt=bad)
