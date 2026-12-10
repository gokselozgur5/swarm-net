"""Parity tests for a watch step plus a turn from the current pose."""

import math

import pytest

from swarm_net.patrol_escort import EscortInput, patrol_escort


def _sample(tx, ty, heading, speed, radius):
    return EscortInput(0.0, 0.0, tx, ty, 0.0, heading, speed, 1.0, 1.0, radius)


def test_walks_outside_and_cancels_a_small_yaw_error():
    out = patrol_escort(_sample(10.0, 0.0, 0.2, 5.0, 1.0))
    assert out.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is False
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)
    assert out.aim_rad == pytest.approx(0.0, abs=1e-12)
    assert out.error_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_holds_inside_and_yaws_toward_the_aim():
    out = patrol_escort(_sample(0.0, 3.0, 0.0, 0.0, 4.0))
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.distance_m == pytest.approx(3.0, abs=1e-12)
    assert out.captured is True
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)
    assert out.aim_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.applied_rad == pytest.approx(1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)


def test_entering_the_radius_keeps_the_leg_eta():
    out = patrol_escort(_sample(10.0, 0.0, 0.0, 5.0, 6.0))
    assert out.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is True
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
