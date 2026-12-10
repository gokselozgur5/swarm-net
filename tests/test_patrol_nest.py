"""Parity tests for finishing the short home leg."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_nest import NestInput, patrol_nest
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt, nest_dt):
    return NestInput(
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
        nest_dt,
        1.0,
        0.80,
        1.0,
    )


def test_a_short_remainder_snaps_onto_home():
    out = patrol_nest(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0), [_juicy()])
    assert out.switch is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(2.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(-1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 3.0, abs=1e-12)


def test_a_shortfall_stays_and_accepts_a_zero_nest():
    out = patrol_nest(_gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0), [_juicy()])
    assert out.switch is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_an_arrival_that_is_already_home_accepts_a_zero_nest():
    out = patrol_nest(_gate(), _score(), _sample(2.0, 4.0, 0.0, 0.0), [_juicy()])
    assert out.switch is True
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 1.0, abs=1e-12)


def test_a_zero_nest_on_a_live_remainder_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_nest(_gate(), _score(), _sample(2.0, 1.0, 1.0, 0.0), [_juicy()])
