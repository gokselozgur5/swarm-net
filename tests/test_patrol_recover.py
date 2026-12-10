"""Parity tests for keeping a run, or yawing toward home in place."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_recover import RecoverInput, patrol_recover


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(tx, hy, heading, max_speed, dt, rate, soc):
    return RecoverInput(0.0, 0.0, tx, 0.0, 0.0, hy, 0.0, heading, max_speed, rate, dt, 1.0, soc, 1.0)


def test_continue_keeps_the_run():
    out = patrol_recover(_cfg(), _sample(10.0, 0.0, 0.2, 4.0, 2.0, 1.0, 0.80))
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_return_yaws_toward_home_and_stays_put():
    out = patrol_recover(_cfg(), _sample(100.0, 50.0, 0.0, 4.0, 1.0, 1.0, 0.30))
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)


def test_a_zero_rate_on_return_is_rejected():
    with pytest.raises(ValueError, match="max_rate_rad_s must be finite and > 0"):
        patrol_recover(_cfg(), _sample(100.0, 50.0, 0.0, 4.0, 1.0, 0.0, 0.30))
