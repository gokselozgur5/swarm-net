"""Parity tests for a gated walk and yaw from the current pose."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_sortie import SortieInput, patrol_sortie


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(x, tx, hx, hy, heading, speed, rate, soc):
    return SortieInput(x, 0.0, tx, 0.0, hx, hy, 0.0, heading, speed, rate, 1.0, 1.0, soc, 1.0)


def test_continue_walks_and_yaws_from_the_current_pose():
    out = patrol_sortie(_cfg(), _sample(2.0, 12.0, 2.0, 0.0, 0.2, 5.0, 1.0, 0.80))
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.x_m == pytest.approx(7.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.captured is False
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_return_holds_the_pose_and_the_heading():
    out = patrol_sortie(_cfg(), _sample(0.0, 100.0, 0.0, 50.0, 0.2, 5.0, 0.0, 0.30))
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.distance_m == pytest.approx(100.0, abs=1e-12)
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.2, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
