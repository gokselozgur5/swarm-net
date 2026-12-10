"""Parity tests for a handoff that waits for a continue inside the radius."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_relief import ReliefInput, patrol_relief
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(tx, hy, radius, soc):
    return ReliefInput(0.0, 0.0, tx, 0.0, 0.0, hy, 0.0, 0.0, 5.0, 1.0, 1.0, radius, soc, 1.0)


def test_outside_does_not_switch():
    out = patrol_relief(_gate(), _score(), _sample(10.0, 0.0, 1.0, 0.80), [_juicy()])
    assert out.decision == PatrolBatteryDecision.CONTINUE_PATROL
    assert out.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.captured is False
    assert out.switch is False
    assert out.sector_id is None


def test_a_capture_hands_off_the_best_sector():
    out = patrol_relief(_gate(), _score(), _sample(10.0, 0.0, 6.0, 0.80), [_juicy()])
    assert out.captured is True
    assert out.x_m == pytest.approx(5.0, abs=1e-12)
    assert out.eta_s == pytest.approx(1.0, abs=1e-12)
    assert out.switch is True
    assert out.sector_id == 2
    assert out.score == pytest.approx(119.5, abs=1e-12)


def test_a_return_inside_the_radius_does_not_switch():
    out = patrol_relief(_gate(), _score(), _sample(3.0, 50.0, 4.0, 0.24), [_juicy()])
    assert out.decision == PatrolBatteryDecision.RETURN_TO_CHARGE
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(1.0, abs=1e-12)
    assert out.switch is False
    assert out.sector_id is None
