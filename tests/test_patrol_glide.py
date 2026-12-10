"""Parity tests for the closing speed of the step after the caught nose."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_glide import GlideInput, patrol_glide


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(target_x, next_x, next_y, home_y, heading, soc):
    return GlideInput(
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
        1.0,
        1.0,
        soc,
        1.0,
    )


def test_the_new_leg_closes_at_the_step_speed():
    out = patrol_glide(_cfg(), _sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80))
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.captured is False


def test_finishing_the_old_leg_closes_at_zero():
    out = patrol_glide(_cfg(), _sample(10.0, 100.0, 0.0, 50.0, 0.2, 0.30))
    assert out.took_new is False
    assert out.x_m == pytest.approx(10.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.captured is True
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_hold_closes_at_zero():
    out = patrol_glide(_cfg(), _sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30))
    assert out.took_new is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
