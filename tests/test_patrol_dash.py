"""Parity tests for one paced step from the current pose."""

import pytest

from swarm_net.patrol_dash import DashInput, patrol_dash


def _sample(tx, heading, max_speed, dt, radius):
    return DashInput(0.0, 0.0, tx, 0.0, 0.0, heading, max_speed, 1.0, dt, radius)


def test_the_cap_limits_the_step():
    out = patrol_dash(_sample(10.0, 0.2, 4.0, 2.0, 1.0))
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.eta_s == pytest.approx(0.5, abs=1e-12)
    assert out.reached is False
    assert out.captured is False
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_an_open_cap_arrives_in_one_step():
    out = patrol_dash(_sample(10.0, 0.0, 5.0, 4.0, 1.0))
    assert out.speed_mps == pytest.approx(2.5, abs=1e-12)
    assert out.x_m == pytest.approx(10.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.reached is True
    assert out.captured is True
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)


def test_inside_the_radius_the_pose_stays():
    out = patrol_dash(_sample(3.0, 0.2, 5.0, 1.0, 4.0))
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(3.0, abs=1e-12)
    assert out.captured is True
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
