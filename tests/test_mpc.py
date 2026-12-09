"""Unit tests for Model Predictive Control trajectory tracker."""

import math

import pytest

from swarm_net.mpc import MPCConfig, MPCState, MPCTracker


def test_solve_step_empty_reference_returns_zero() -> None:
    tracker = MPCTracker()
    state = MPCState(x=1.0, y=2.0, vx=0.5, vy=-0.5)
    assert tracker.solve_step(state, []) == (0.0, 0.0)


def test_solve_step_clamps_acceleration() -> None:
    cfg = MPCConfig(max_accel=2.5)
    tracker = MPCTracker(cfg)
    state = MPCState(x=0.0, y=0.0)
    far_ref = [MPCState(x=100.0, y=-100.0)] * 5
    ax, ay = tracker.solve_step(state, far_ref)
    assert math.isclose(ax, 2.5)
    assert math.isclose(ay, -2.5)


def test_track_converges_toward_target() -> None:
    cfg = MPCConfig(horizon=6, dt=0.1, max_accel=8.0)
    tracker = MPCTracker(cfg)
    initial = MPCState(x=0.0, y=0.0)
    reference = [MPCState(x=5.0, y=3.0) for _ in range(40)]
    traj = tracker.track(initial, reference)
    assert len(traj) == 41
    final_dist = math.hypot(traj[-1].x - 5.0, traj[-1].y - 3.0)
    init_dist = math.hypot(initial.x - 5.0, initial.y - 3.0)
    assert final_dist < init_dist * 0.25


def test_config_rejects_invalid_bounds() -> None:
    with pytest.raises(ValueError):
        MPCConfig(horizon=0)
    with pytest.raises(ValueError):
        MPCConfig(dt=0.0)
    with pytest.raises(ValueError):
        MPCConfig(max_accel=-1.0)
    with pytest.raises(ValueError):
        MPCConfig(r_acc=-0.1)
