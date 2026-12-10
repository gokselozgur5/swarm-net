"""Parity tests for one more step toward home after the nose."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_inch import InchInput, patrol_inch
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt):
    return InchInput(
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
        2.0,
        1.0,
        1.0,
        press_dt,
        1.0,
        haul_dt,
        1.0,
        inch_dt,
        1.0,
        0.80,
        1.0,
    )


def test_a_short_home_leg_takes_one_more_step():
    out = patrol_inch(_gate(), _score(), _sample(2.0, 1.0, 1.0), [_juicy()])
    assert out.switch is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(2.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 2.0, abs=1e-12)


def test_a_shortfall_stays_and_accepts_a_zero_inch():
    out = patrol_inch(_gate(), _score(), _sample(1.0, 0.0, 0.0), [_juicy()])
    assert out.switch is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_an_arrival_home_accepts_a_zero_inch():
    out = patrol_inch(_gate(), _score(), _sample(2.0, 4.0, 0.0), [_juicy()])
    assert out.switch is True
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 1.0, abs=1e-12)


def test_a_zero_inch_on_a_live_leg_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_inch(_gate(), _score(), _sample(2.0, 1.0, 0.0), [_juicy()])
