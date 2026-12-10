"""Parity tests for the closing speed along the leg that was walked."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_draft import DraftInput, patrol_draft


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(target_x, next_x, next_y, home_y, heading, soc):
    return DraftInput(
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


def test_a_taken_order_closes_along_the_new_leg():
    out = patrol_draft(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80))
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(4.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(6.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)


def test_a_kept_leg_closes_along_the_old_target():
    out = patrol_draft(_cfg(), _sample(10.0, 100.0, 0.0, 50.0, 0.2, 0.30))
    assert out.took_new is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)


def test_a_hold_closes_at_zero():
    out = patrol_draft(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30))
    assert out.took_new is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_arrival_on_the_new_order_closes_at_zero():
    out = patrol_draft(_cfg(), _sample(10.0, 8.0, 3.0, 0.0, 0.0, 0.80))
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(3.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
