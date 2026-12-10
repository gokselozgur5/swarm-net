"""Parity tests for taking a new order only while the gate says continue."""

import pytest

from swarm_net.patrol_accept import AcceptInput, patrol_accept
from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(next_x, next_y, home_y, soc, rate):
    return AcceptInput(
        0.0,
        0.0,
        10.0,
        0.0,
        next_x,
        next_y,
        0.0,
        home_y,
        0.0,
        0.2,
        4.0,
        rate,
        2.0,
        1.0,
        1.0,
        soc,
        1.0,
    )


def test_a_continue_walks_the_new_order_from_here():
    out = patrol_accept(_cfg(), _sample(8.0, 10.0, 0.0, 0.80, 1.0))
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(4.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)
    assert out.captured is False


def test_a_return_keeps_the_pose_when_the_old_leg_would_fit():
    out = patrol_accept(_cfg(), _sample(100.0, 0.0, 50.0, 0.30, 0.0))
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.2, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(100.0, abs=1e-12)
    assert out.captured is False
