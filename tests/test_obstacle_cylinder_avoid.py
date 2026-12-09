"""Unit tests for obstacle_cylinder_avoid."""

import math
import pytest

from swarm_net.obstacle_cylinder_avoid import (
    AvoidConfig,
    CylinderObstacle,
    compute_avoid_velocity,
)


def _obs() -> CylinderObstacle:
    return CylinderObstacle(cx=0.0, cy=0.0, radius=10.0, min_z=0.0, max_z=50.0)


def test_invalid_inputs_rejected() -> None:
    cfg = AvoidConfig()
    with pytest.raises(ValueError):
        compute_avoid_velocity((math.nan, 0.0, 10.0), (1.0, 0.0, 0.0), _obs(), cfg)
    bad_obs = CylinderObstacle(cx=0.0, cy=0.0, radius=-1.0, min_z=0.0, max_z=50.0)
    with pytest.raises(ValueError):
        compute_avoid_velocity((0.0, 0.0, 10.0), (1.0, 0.0, 0.0), bad_obs, cfg)


def test_altitude_clearance_passes_through() -> None:
    cfg = AvoidConfig()
    vel = (5.0, 2.0, 0.0)
    assert compute_avoid_velocity((0.0, 0.0, 60.0), vel, _obs(), cfg) == vel


def test_tangent_bypass_and_speed_cap() -> None:
    cfg = AvoidConfig()
    out = compute_avoid_velocity((-12.0, 1.0, 20.0), (10.0, 0.0, 0.0), _obs(), cfg)
    speed = math.sqrt(out[0] ** 2 + out[1] ** 2 + out[2] ** 2)
    assert speed <= cfg.max_speed + 1e-9
    assert out[1] > 0.0
