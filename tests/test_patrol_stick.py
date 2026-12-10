"""Parity tests for keeping the old leg when the new order does not fit."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_stick import StickInput, patrol_stick


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(target_x, next_x, next_y, home_y, soc):
    return StickInput(
        0.0,
        0.0,
        target_x,
        0.0,
        next_x,
        next_y,
        0.0,
        home_y,
        0.0,
        0.2,
        4.0,
        1.0,
        2.0,
        1.0,
        1.0,
        soc,
        1.0,
    )


def test_a_fitting_new_order_is_taken():
    out = patrol_stick(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.80))
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(4.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)
    assert out.captured is False


def test_a_refused_new_order_keeps_the_old_leg():
    out = patrol_stick(_cfg(), _sample(10.0, 100.0, 0.0, 50.0, 0.30))
    assert out.took_new is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)


def test_both_returns_hold_the_pose():
    out = patrol_stick(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.30))
    assert out.took_new is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.2, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(100.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
