"""Parity tests for leaving home on a new order."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_depart import DepartInput, patrol_depart
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt, nest_dt, depart_x, depart_dt):
    return DepartInput(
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
        1.0,
        0.80,
        1.0,
    )


def test_a_fitting_order_leaves_from_home():
    out = patrol_depart(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0), [_juicy()])
    assert out.departed is True
    assert out.x_m == pytest.approx(12.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(6.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 2.0, abs=1e-12)


def test_a_leg_that_does_not_fit_stays_on_home():
    out = patrol_depart(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 608.0, 0.0), [_juicy()])
    assert out.departed is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 3.0, abs=1e-12)


def test_a_shortfall_stays_out_and_accepts_a_zero_depart():
    out = patrol_depart(_gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0, 18.0, 0.0), [_juicy()])
    assert out.departed is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_a_zero_depart_tick_on_a_fitting_order_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_depart(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 0.0), [_juicy()])
