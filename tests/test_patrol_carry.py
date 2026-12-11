"""Parity tests for the closing speed of the step off the station."""

from dataclasses import replace

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_carry import CarryInput, patrol_carry
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, onward_x, onward_dt, haul=1.0, inch=1.0, nest=1.0, depart=1.0, push=1.0, alight=1.0):
    return CarryInput(
        0.0,
        0.0,
        10.0,
        0.0,
        8.0,
        10.0,
        8.0,
        0.0,
        18.0,
        0.0,
        onward_x,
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
        1.0,
        1.0,
        2.0,
        1.0,
        1.0,
        press_dt,
        1.0,
        haul,
        1.0,
        inch,
        1.0,
        nest,
        depart,
        1.0,
        push,
        alight,
        onward_dt,
        1.0,
        0.80,
        1.0,
    )


def test_the_step_off_the_station_closes_at_the_flown_speed():
    out = patrol_carry(_gate(), _score(), _sample(2.0, 28.0, 1.0), [_juicy()])
    assert out.onward is True
    assert out.x_m == pytest.approx(22.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(6.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_leg_that_does_not_fit_closes_at_zero():
    out = patrol_carry(_gate(), _score(), _sample(2.0, 608.0, 0.0), [_juicy()])
    assert out.onward is False
    assert out.x_m == pytest.approx(18.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_shortfall_closes_at_zero():
    out = patrol_carry(
        _gate(),
        _score(),
        _sample(1.0, 28.0, 0.0, haul=0.0, inch=0.0, nest=0.0, depart=0.0, push=0.0, alight=0.0),
        [_juicy()],
    )
    assert out.onward is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_near_arrival_does_not_close_faster_than_the_step():
    out = patrol_carry(
        _gate(),
        _score(),
        replace(_sample(2.0, 24.12, 2.55), onward_y_m=8.16),
        [_juicy()],
    )
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.closure_mps <= 4.0
