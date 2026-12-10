"""Parity tests for one more step after the nose has caught the leg."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_press import PressInput, patrol_press


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(target_x, next_x, next_y, home_y, heading, soc, press_dt):
    return PressInput(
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
        1.0,
        2.0,
        1.0,
        1.0,
        press_dt,
        1.0,
        soc,
        1.0,
    )


def test_the_extra_step_follows_the_new_leg_with_the_caught_heading():
    out = patrol_press(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80, 1.0))
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.eta_s == pytest.approx(0.5, abs=1e-12)
    assert out.captured is False


def test_the_extra_step_finishes_the_old_leg():
    out = patrol_press(_cfg(), _sample(10.0, 100.0, 0.0, 50.0, 0.2, 0.30, 1.0))
    assert out.took_new is False
    assert out.x_m == pytest.approx(10.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(2.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True


def test_a_hold_does_not_walk_and_accepts_a_zero_press_tick():
    out = patrol_press(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30, 0.0))
    assert out.took_new is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(100.0, abs=1e-12)
    assert out.captured is False


def test_a_zero_press_tick_on_a_live_leg_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_press(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80, 0.0))
