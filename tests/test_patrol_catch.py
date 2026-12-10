"""Parity tests for yawing the remaining slip without moving the pose."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_catch import CatchInput, patrol_catch


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(target_x, next_x, next_y, home_y, heading, soc, rate, catch_rate):
    return CatchInput(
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
        catch_rate,
        2.0,
        1.0,
        1.0,
        1.0,
        soc,
        1.0,
    )


def test_the_next_tick_faces_the_new_leg_without_leaving_the_pose():
    out = patrol_catch(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80, 1.0, 1.0))
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(4.0, abs=1e-12)
    owed = math.pi / 2 - 1.0
    assert out.slip_rad == pytest.approx(owed, abs=1e-12)
    assert out.applied_rad == pytest.approx(owed, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_a_matched_heading_does_not_require_a_catch_rate():
    out = patrol_catch(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.0, 0.30, 0.0, 0.0))
    assert out.took_new is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.slip_rad == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_hold_yaws_the_old_error_in_place():
    out = patrol_catch(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30, 1.0, 1.0))
    assert out.took_new is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.slip_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_zero_catch_rate_on_a_real_slip_is_rejected():
    with pytest.raises(ValueError, match="max_rate"):
        patrol_catch(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80, 1.0, 0.0))
