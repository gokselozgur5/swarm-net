"""Parity tests for one walk and one turn from the current pose."""

import math

import pytest

from swarm_net.patrol_stride import StrideInput, patrol_stride


def _sample(x, y, tx, ty, heading, speed, rate, dt):
    return StrideInput(x, y, tx, ty, 0.0, heading, speed, rate, dt)


def test_walks_and_turns_from_the_current_pose():
    out = patrol_stride(_sample(2.0, -3.0, 12.0, -3.0, 0.2, 5.0, 1.0, 1.0))
    assert out.x_m == 7.0
    assert out.y_m == -3.0
    assert out.remaining_m == 5.0
    assert out.reached is False
    assert out.aim_rad == pytest.approx(0.0, abs=1e-12)
    assert out.error_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_large_yaw_error_is_clamped():
    out = patrol_stride(_sample(0.0, 0.0, 0.0, 10.0, 0.0, 5.0, 0.4, 0.5))
    assert out.x_m == 0.0
    assert out.y_m == 2.5
    assert out.remaining_m == 7.5
    assert out.aim_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.2, abs=1e-12)


def test_a_stopped_vehicle_holds_its_pose():
    out = patrol_stride(_sample(2.0, -3.0, 12.0, -3.0, 0.2, 0.0, 1.0, 1.0))
    assert out.x_m == 2.0
    assert out.y_m == -3.0
    assert out.remaining_m == 10.0
    assert out.reached is False
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
