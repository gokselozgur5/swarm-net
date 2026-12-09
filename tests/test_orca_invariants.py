"""Deterministic invariant and boundary tests for 3D ORCA collision avoidance."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.orca import OrcaConfig, clamp_velocity_3d, resolve_swarm_velocities


def _speed(v: Vec3) -> float:
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def test_head_on_two_agent_avoidance_symmetry() -> None:
    """Two identical agents approaching head-on receive opposite symmetric velocities."""
    cfg = OrcaConfig(agent_radius=1.5, time_horizon=3.0, max_speed=10.0)
    positions = {"a": Vec3(-4.0, 0.0, 0.0), "b": Vec3(4.0, 0.0, 0.0)}
    velocities = {"a": Vec3(5.0, 0.0, 0.0), "b": Vec3(-5.0, 0.0, 0.0)}
    preferred = {"a": Vec3(5.0, 0.0, 0.0), "b": Vec3(-5.0, 0.0, 0.0)}

    resolved = resolve_swarm_velocities(positions, velocities, preferred, cfg)
    va, vb = resolved["a"], resolved["b"]

    assert va.x == pytest.approx(-vb.x, abs=1e-6)
    assert va.y == pytest.approx(-vb.y, abs=1e-6)
    assert va.z == pytest.approx(-vb.z, abs=1e-6)
    assert va.x < 5.0


@pytest.mark.parametrize("max_speed", [0.0, 2.5, 12.0])
def test_speed_bound_enforcement(max_speed: float) -> None:
    """Resolved velocity magnitude never exceeds configured max_speed."""
    cfg = OrcaConfig(max_speed=max_speed)
    v = clamp_velocity_3d(
        pos_self=Vec3(0.0, 0.0, 0.0),
        vel_self=Vec3(0.0, 0.0, 0.0),
        pref_vel=Vec3(30.0, -40.0, 50.0),
        neighbors=[(Vec3(3.5, 0.0, 0.0), Vec3(-4.0, 0.0, 0.0))],
        config=cfg,
    )
    assert _speed(v) <= max_speed + 1e-6


def test_stationary_obstacle_avoidance() -> None:
    """Agent moving toward a stationary neighbor is deflected or slowed."""
    cfg = OrcaConfig(agent_radius=1.5, time_horizon=3.0, max_speed=10.0)
    v = clamp_velocity_3d(
        pos_self=Vec3(0.0, 0.0, 0.0),
        vel_self=Vec3(6.0, 0.0, 0.0),
        pref_vel=Vec3(6.0, 0.0, 0.0),
        neighbors=[(Vec3(4.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0))],
        config=cfg,
    )
    assert v.x < 6.0
    assert _speed(v) <= cfg.max_speed + 1e-6


def test_coincident_agent_safety() -> None:
    """Coincident agents at identical positions produce finite, bounded velocities."""
    cfg = OrcaConfig(agent_radius=1.5, max_speed=10.0)
    v = clamp_velocity_3d(
        pos_self=Vec3(1.0, 2.0, 3.0),
        vel_self=Vec3(0.0, 0.0, 0.0),
        pref_vel=Vec3(2.0, 0.0, 0.0),
        neighbors=[(Vec3(1.0, 2.0, 3.0), Vec3(0.0, 0.0, 0.0))],
        config=cfg,
    )
    assert math.isfinite(v.x) and math.isfinite(v.y) and math.isfinite(v.z)
    assert _speed(v) <= cfg.max_speed + 1e-6


@pytest.mark.parametrize("bad_val", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_inputs_rejected(bad_val: float) -> None:
    """NaN and infinity components raise ValueError instead of propagating."""
    with pytest.raises(ValueError, match="finite"):
        clamp_velocity_3d(
            pos_self=Vec3(bad_val, 0.0, 0.0),
            vel_self=Vec3(0.0, 0.0, 0.0),
            pref_vel=Vec3(1.0, 0.0, 0.0),
            neighbors=[],
        )
    with pytest.raises(ValueError, match="finite"):
        clamp_velocity_3d(
            pos_self=Vec3(0.0, 0.0, 0.0),
            vel_self=Vec3(0.0, 0.0, 0.0),
            pref_vel=Vec3(1.0, 0.0, 0.0),
            neighbors=[(Vec3(1.0, bad_val, 0.0), Vec3(0.0, 0.0, 0.0))],
        )
