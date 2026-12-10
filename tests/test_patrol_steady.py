"""Parity tests for truing the nose again after the extra step."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_steady import SteadyInput, patrol_steady


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt, steady_rate, steady_dt):
    return SteadyInput(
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
        1.0,
        steady_rate,
        2.0,
        1.0,
        1.0,
        press_dt,
        1.0,
        haul_dt,
        1.0,
        inch_dt,
        steady_dt,
        1.0,
        0.80,
        1.0,
    )


def test_the_nose_turns_toward_home_after_the_extra_step():
    out = patrol_steady(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 1.0), [_juicy()])
    assert out.switch is True
    assert out.y_m == pytest.approx(2.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 3.0, abs=1e-12)


def test_a_shortfall_keeps_its_heading():
    out = patrol_steady(_gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0, 0.0), [_juicy()])
    assert out.switch is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_an_arrival_home_keeps_the_quit_heading():
    out = patrol_steady(_gate(), _score(), _sample(2.0, 4.0, 0.0, 0.0, 0.0), [_juicy()])
    assert out.switch is True
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 1.0, abs=1e-12)


def test_a_zero_steady_rate_on_a_live_step_is_rejected():
    with pytest.raises(ValueError, match="max_rate"):
        patrol_steady(_gate(), _score(), _sample(2.0, 1.0, 1.0, 0.0, 1.0), [_juicy()])
