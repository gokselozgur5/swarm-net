"""Parity tests for finishing the nose onto the order that left home."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_bear import BearInput, patrol_bear
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt, nest_dt, depart_x, depart_dt, bear_rate, bear_dt):
    return BearInput(
        0.0,
        0.0,
        10.0,
        0.0,
        8.0,
        10.0,
        8.0,
        0.0,
        depart_x,
        0.0,
        0.0,
        0.2,
        4.0,
        1.0,
        1.0,
        1.0,
        1.0,
        1.0,
        1.0,
        bear_rate,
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
        depart_dt,
        bear_dt,
        1.0,
        0.80,
        1.0,
    )


def test_the_nose_finishes_onto_the_order_that_left_home():
    out = patrol_bear(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 1.0, 1.0), [_juicy()])
    assert out.departed is True
    assert out.x_m == pytest.approx(12.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(2.0 - math.pi / 2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_refused_leg_keeps_the_home_heading():
    out = patrol_bear(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0), [_juicy()])
    assert out.departed is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 3.0, abs=1e-12)


def test_a_shortfall_keeps_its_heading():
    out = patrol_bear(_gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0, 18.0, 0.0, 0.0, 0.0), [_juicy()])
    assert out.departed is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_a_zero_bear_rate_on_a_live_departure_is_rejected():
    with pytest.raises(ValueError, match="max_rate"):
        patrol_bear(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 0.0, 1.0), [_juicy()])
