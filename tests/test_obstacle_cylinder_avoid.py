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


def test_horizontal_speed_below_half_max_speed_rejected() -> None:
    cfg = AvoidConfig()
    obs = CylinderObstacle(0.0, 0.0, 10.0, 0.0, 50.0)
    pos = (0.0, 5.0, 10.0)
    fast = compute_avoid_velocity(pos, (8.0, 0.0, 0.0), obs, cfg)
    assert fast == pytest.approx((7.0588235294117645, 13.235294117647058, 0.0))
    half = compute_avoid_velocity(pos, (7.5, 0.0, 0.0), obs, cfg)
    assert half == pytest.approx((6.708203932499369, 13.416407864998739, 0.0))
    with pytest.raises(ValueError, match="horizontal speed must be at least half max_speed"):
        compute_avoid_velocity(pos, (1.0, 0.0, 0.0), obs, cfg)


def test_tangent_bypass_and_speed_cap() -> None:
    cfg = AvoidConfig()
    out = compute_avoid_velocity((-12.0, 1.0, 20.0), (10.0, 0.0, 0.0), _obs(), cfg)
    speed = math.sqrt(out[0] ** 2 + out[1] ** 2 + out[2] ** 2)
    assert speed <= cfg.max_speed + 1e-9
    assert out[1] > 0.0
