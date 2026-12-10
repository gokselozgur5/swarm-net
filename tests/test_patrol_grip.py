"""Parity tests for yawing home only when neither order was walked."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_grip import GripInput, patrol_grip


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(target_x, next_x, next_y, home_y, heading, radius, soc, rate):
    return GripInput(
        0.0,
        0.0,
        target_x,
        0.0,
        next_x,
        next_y,
        0.0,
        home_y,
        0.0,
        heading,
        4.0,
        rate,
        2.0,
        1.0,
        radius,
        soc,
        1.0,
    )


def test_a_taken_order_keeps_its_heading():
    out = patrol_grip(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.2, 1.0, 0.80, 1.0))
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(4.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)


def test_a_kept_leg_does_not_yaw_home():
    out = patrol_grip(_cfg(), _sample(10.0, 100.0, 0.0, 50.0, 0.2, 1.0, 0.30, 1.0))
    assert out.took_new is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)


def test_a_hold_inside_the_old_radius_does_not_yaw_home():
    out = patrol_grip(_cfg(), _sample(3.0, 100.0, 0.0, 50.0, 0.2, 4.0, 0.30, 1.0))
    assert out.took_new is False
    assert out.captured is True
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_neither_order_yaws_toward_home():
    out = patrol_grip(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.0, 1.0, 0.30, 1.0))
    assert out.took_new is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.applied_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_a_zero_rate_on_that_yaw_is_rejected():
    with pytest.raises(ValueError, match="max_rate"):
        patrol_grip(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.0, 1.0, 0.30, 0.0))
