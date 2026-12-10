"""Parity tests for closure and a sector switch from the same step."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_dock import DockInput, patrol_dock
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(target_x, next_x, next_y, home_y, soc, press_dt):
    return DockInput(
        0.0,
        0.0,
        target_x,
        0.0,
        next_x,
        next_y,
        0.0,
        home_y,
        0.0,
        0.2,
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


def test_a_short_leg_keeps_its_closure_and_does_not_switch():
    out = patrol_dock(_gate(), _score(), _sample(10.0, 8.0, 10.0, 0.0, 0.80, 1.0), [_juicy()])
    assert out.took_new is True
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.captured is False
    assert out.switch is False


def test_an_arrival_closes_at_zero_and_switches():
    out = patrol_dock(_gate(), _score(), _sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0), [_juicy()])
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(10.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
    assert out.switch is True
    assert out.sector_id == 2
    assert out.sector_score == pytest.approx(119.5, abs=1e-12)


def test_a_hold_closes_at_zero_and_does_not_switch():
    out = patrol_dock(_gate(), _score(), _sample(100.0, 80.0, 0.0, 50.0, 0.30, 1.0), [_juicy()])
    assert out.took_new is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
    assert out.switch is False
