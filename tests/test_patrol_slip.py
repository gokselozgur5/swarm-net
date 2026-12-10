"""Parity tests for the heading still short of the walked leg."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_slip import SlipInput, patrol_slip


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(target_x, next_x, next_y, home_y, heading, soc):
    return SlipInput(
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
        1.0,
        2.0,
        1.0,
        1.0,
        soc,
        1.0,
    )


def test_a_taken_order_still_owes_the_uncapped_turn():
    out = patrol_slip(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80))
    assert out.took_new is True
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.slip_rad == pytest.approx(math.pi / 2 - 1.0, abs=1e-12)


def test_a_kept_leg_is_already_on_heading():
    out = patrol_slip(_cfg(), _sample(10.0, 100.0, 0.0, 50.0, 0.2, 0.30))
    assert out.took_new is False
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.slip_rad == pytest.approx(0.0, abs=1e-12)


def test_a_hold_keeps_the_heading_error_to_the_old_leg():
    out = patrol_slip(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30))
    assert out.took_new is False
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
    assert out.slip_rad == pytest.approx(-0.2, abs=1e-12)


def test_arrival_has_no_slip():
    out = patrol_slip(_cfg(), _sample(10.0, 8.0, 3.0, 0.0, 0.0, 0.80))
    assert out.took_new is True
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.slip_rad == pytest.approx(0.0, abs=1e-12)
