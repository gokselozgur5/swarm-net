"""Deterministic invariant and boundary tests for swarm_net.cbf_3d."""

import math
import pytest

from swarm_net.cbf_3d import CBFConfig, CBFSafetyFilter, Obstacle3D


def test_safe_nominal_control_preserved() -> None:
    """Nominal velocity well inside safe region is returned unchanged."""
    filt = CBFSafetyFilter(CBFConfig(max_speed=15.0))
    pos = (0.0, 0.0, 20.0)
    u_nom = (3.0, -2.0, 1.0)
    obs = [Obstacle3D(center=(50.0, 0.0, 20.0), radius=2.0)]
    u_safe = filt.filter_velocity(pos, u_nom, obstacles=obs, neighbors=[(0.0, 50.0, 20.0)])
    assert u_safe == pytest.approx(u_nom, abs=1e-9)


def test_unsafe_approaching_velocity_projected_to_safe_halfspace() -> None:
    """Velocity heading straight into an obstacle is projected to the safe half-space."""
    cfg = CBFConfig(alpha=2.0, max_speed=15.0)
    filt = CBFSafetyFilter(cfg)
    pos = (0.0, 0.0, 10.0)
    obs = Obstacle3D(center=(3.0, 0.0, 10.0), radius=2.0)
    u_safe = filt.filter_velocity(pos, (10.0, 0.0, 0.0), obstacles=[obs])
    diff_x = pos[0] - obs.center[0]
    h = diff_x * diff_x - obs.radius * obs.radius
    assert 2.0 * diff_x * u_safe[0] >= -cfg.alpha * h - 1e-6
    assert u_safe[0] < 10.0


def test_symmetric_two_agent_repulsion() -> None:
    """Two agents approaching symmetrically receive mirrored safe velocities."""
    filt = CBFSafetyFilter(CBFConfig(alpha=2.0, min_separation=4.0, max_speed=15.0))
    pos_a = (-1.5, 0.0, 10.0)
    pos_b = (1.5, 0.0, 10.0)
    u_a = filt.filter_velocity(pos_a, (5.0, 0.0, 0.0), neighbors=[pos_b])
    u_b = filt.filter_velocity(pos_b, (-5.0, 0.0, 0.0), neighbors=[pos_a])
    assert u_a[0] == pytest.approx(-u_b[0], abs=1e-9)
    assert u_a[1] == pytest.approx(-u_b[1], abs=1e-9)
    assert u_a[2] == pytest.approx(u_b[2], abs=1e-9)


def test_coincident_agent_guard_returns_finite_velocity() -> None:
    """Coincident neighbor with zero normal does not divide by zero."""
    filt = CBFSafetyFilter(CBFConfig(min_separation=2.0, max_speed=15.0))
    pos = (0.0, 0.0, 10.0)
    u_safe = filt.filter_velocity(pos, (2.0, 1.0, 0.0), neighbors=[pos])
    assert all(math.isfinite(x) for x in u_safe)


@pytest.mark.parametrize(
    ("pos", "u_nom"),
    [
        ((math.nan, 0.0, 10.0), (1.0, 0.0, 0.0)),
        ((0.0, math.inf, 10.0), (1.0, 0.0, 0.0)),
        ((0.0, 0.0, 10.0), (0.0, -math.inf, 0.0)),
    ],
)
def test_nan_and_inf_inputs_rejected(pos: tuple[float, float, float], u_nom: tuple[float, float, float]) -> None:
    """Non-finite position or nominal velocity raises ValueError."""
    filt = CBFSafetyFilter()
    with pytest.raises(ValueError, match="finite"):
        filt.filter_velocity(pos, u_nom)
