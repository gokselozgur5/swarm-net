"""Parity tests for keeping a sortie, or yawing toward home in place."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_recall import RecallInput, patrol_recall


def _cfg():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _sample(x, tx, hx, hy, heading, rate, soc):
    return RecallInput(x, 0.0, tx, 0.0, hx, hy, 0.0, heading, 5.0, rate, 1.0, 1.0, soc, 1.0)


def test_continue_keeps_the_sortie():
    out = patrol_recall(_cfg(), _sample(2.0, 12.0, 2.0, 0.0, 0.2, 1.0, 0.80))
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.x_m == pytest.approx(7.0, abs=1e-12)
    assert out.captured is False
    assert out.distance_m == pytest.approx(5.0, abs=1e-12)
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-0.2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_return_yaws_toward_home_and_stays_put():
    out = patrol_recall(_cfg(), _sample(0.0, 100.0, 0.0, 50.0, 0.0, 1.0, 0.30))
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.distance_m == pytest.approx(100.0, abs=1e-12)
    assert out.eta_s == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)


def test_a_zero_rate_on_return_is_rejected():
    with pytest.raises(ValueError, match="max_rate_rad_s must be finite and > 0"):
        patrol_recall(_cfg(), _sample(0.0, 100.0, 0.0, 50.0, 0.0, 0.0, 0.30))
