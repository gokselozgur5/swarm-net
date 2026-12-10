"""Parity tests for yawing home when a new order is refused."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_decline import DeclineInput, patrol_decline


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(next_x, next_y, home_y, heading, soc, rate):
    return DeclineInput(
        0.0,
        0.0,
        10.0,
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
        1.0,
        soc,
        1.0,
    )


def test_a_continue_keeps_the_heading_the_order_set():
    out = patrol_decline(_cfg(), _sample(8.0, 10.0, 0.0, 0.2, 0.80, 1.0))
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(4.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)
    assert out.captured is False


def test_a_return_yaws_toward_home_in_place():
    out = patrol_decline(_cfg(), _sample(100.0, 0.0, 50.0, 0.0, 0.30, 1.0))
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.applied_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)


def test_a_zero_rate_on_return_is_rejected():
    with pytest.raises(ValueError, match="max_rate"):
        patrol_decline(_cfg(), _sample(100.0, 0.0, 50.0, 0.0, 0.30, 0.0))
