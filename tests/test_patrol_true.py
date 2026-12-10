"""Parity tests for truing the nose onto the homeward track."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_true import TrueInput, patrol_true


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, true_rate, true_dt):
    return TrueInput(
        0.0,
        0.0,
        10.0,
        0.0,
        8.0,
        10.0,
        8.0,
        0.0,
        0.0,
        0.2,
        4.0,
        1.0,
        1.0,
        1.0,
        true_rate,
        2.0,
        1.0,
        1.0,
        press_dt,
        1.0,
        haul_dt,
        true_dt,
        1.0,
        0.80,
        1.0,
    )


def test_a_homeward_step_turns_the_nose_toward_home():
    out = patrol_true(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0), [_juicy()])
    assert out.switch is True
    assert out.y_m == pytest.approx(6.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 2.0, abs=1e-12)


def test_a_shortfall_keeps_its_heading():
    out = patrol_true(_gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0), [_juicy()])
    assert out.switch is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_an_arrival_home_keeps_the_quit_heading():
    out = patrol_true(_gate(), _score(), _sample(2.0, 4.0, 0.0, 0.0), [_juicy()])
    assert out.switch is True
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 1.0, abs=1e-12)


def test_a_zero_true_rate_on_a_live_walk_is_rejected():
    with pytest.raises(ValueError, match="max_rate"):
        patrol_true(_gate(), _score(), _sample(2.0, 1.0, 0.0, 1.0), [_juicy()])
