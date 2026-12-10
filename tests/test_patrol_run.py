"""Parity tests for a dash that waits on the battery gate."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_run import RunInput, patrol_run


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(tx, hy, heading, max_speed, dt, radius, soc):
    return RunInput(0.0, 0.0, tx, 0.0, 0.0, hy, 0.0, heading, max_speed, 1.0, dt, radius, soc, 1.0)


def test_continue_dashes_at_the_paced_speed():
    out = patrol_run(_cfg(), _sample(10.0, 0.0, 0.2, 4.0, 2.0, 1.0, 0.80))
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_return_holds_the_pose_and_the_heading():
    out = patrol_run(_cfg(), _sample(100.0, 50.0, 0.2, 4.0, 1.0, 1.0, 0.30))
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(100.0, abs=1e-12)
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.2, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
