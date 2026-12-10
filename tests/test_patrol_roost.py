"""Parity tests for handing the station when the vehicle is home."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_roost import RoostInput, patrol_roost
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt, nest_dt):
    return RoostInput(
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


def test_a_finished_home_leg_hands_the_station():
    out = patrol_roost(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0), [_juicy()])
    assert out.switch is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 3.0, abs=1e-12)
    assert out.sector_id == 2
    assert out.score == pytest.approx(119.5, abs=1e-12)


def test_a_shortfall_does_not_hand_the_station():
    out = patrol_roost(_gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0), [_juicy()])
    assert out.switch is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.sector_id is None
    assert out.score is None


def test_an_arrival_that_was_already_home_hands_the_station():
    out = patrol_roost(_gate(), _score(), _sample(2.0, 4.0, 0.0, 0.0), [_juicy()])
    assert out.switch is True
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 1.0, abs=1e-12)
    assert out.sector_id == 2
    assert out.score == pytest.approx(119.5, abs=1e-12)
