"""Deterministic invariant and boundary tests for swarm_net.mpc."""

import math
import pytest

from swarm_net.mpc import MPCConfig, MPCState, MPCTracker


def test_zero_error_target_yields_zero_control() -> None:
    """Zero position and velocity error yields near-zero acceleration."""
    tracker = MPCTracker(MPCConfig(horizon=5, dt=0.1))
    state = MPCState(x=2.0, y=-1.0, vx=0.0, vy=0.0)
    ref = [MPCState(x=2.0, y=-1.0, vx=0.0, vy=0.0) for _ in range(5)]
    ax, ay = tracker.solve_step(state, ref)
    assert math.isclose(ax, 0.0, abs_tol=1e-12)
    assert math.isclose(ay, 0.0, abs_tol=1e-12)


def test_control_saturation_bounds_respected() -> None:
    """Large tracking errors are clamped to [-max_accel, max_accel]."""
    cfg = MPCConfig(horizon=4, dt=0.1, max_accel=3.5)
    tracker = MPCTracker(cfg)
    state = MPCState(x=0.0, y=0.0, vx=0.0, vy=0.0)
    ref = [MPCState(x=1000.0, y=-1000.0, vx=0.0, vy=0.0) for _ in range(4)]
    ax, ay = tracker.solve_step(state, ref)
    assert math.isclose(ax, cfg.max_accel, rel_tol=1e-12)
    assert math.isclose(ay, -cfg.max_accel, rel_tol=1e-12)


def test_horizon_one_edge_case() -> None:
    """Horizon=1 computes finite clamped control and advances one step."""
    cfg = MPCConfig(horizon=1, dt=0.2, max_accel=4.0)
    tracker = MPCTracker(cfg)
    state = MPCState(x=0.0, y=0.0, vx=0.0, vy=0.0)
    ref = [MPCState(x=1.0, y=-0.5, vx=0.0, vy=0.0)]
    ax, ay = tracker.solve_step(state, ref)
    assert -cfg.max_accel <= ax <= cfg.max_accel
    assert -cfg.max_accel <= ay <= cfg.max_accel
    assert ax > 0.0 and ay < 0.0


def test_multi_step_convergence_toward_target() -> None:
    """Closed-loop tracking reduces distance to a stationary target."""
    tracker = MPCTracker(MPCConfig(horizon=6, dt=0.1, max_accel=5.0))
    initial = MPCState(x=0.0, y=0.0, vx=0.0, vy=0.0)
    target = MPCState(x=2.0, y=-1.5, vx=0.0, vy=0.0)
    ref = [target for _ in range(25)]
    traj = tracker.track(initial, ref)
    d0 = math.hypot(target.x - traj[0].x, target.y - traj[0].y)
    d_end = math.hypot(target.x - traj[-1].x, target.y - traj[-1].y)
    assert len(traj) == len(ref) + 1
    assert d_end < d0 * 0.25


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_state_and_accel_rejected(bad: float) -> None:
    """NaN and infinity values in state or acceleration raise ValueError."""
    with pytest.raises(ValueError, match="finite"):
        MPCState(x=bad, y=0.0)
    tracker = MPCTracker()
    with pytest.raises(ValueError, match="finite"):
        tracker.step_dynamics(MPCState(x=0.0, y=0.0), (bad, 0.0))
