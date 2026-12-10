"""Parity tests for yielding the old station only after a refused order."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_yield import YieldInput, patrol_yield


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(target_x, next_x, next_y, home_y, heading, radius, soc):
    return YieldInput(
        0.0,
        0.0,
        target_x,
        0.0,
        next_x,
        next_y,
        0.0,
        home_y,
        0.0,
        heading,
        4.0,
        1.0,
        2.0,
        1.0,
        radius,
        soc,
        1.0,
    )


def test_the_old_station_yields_when_the_new_order_was_refused():
    out = patrol_yield(_gate(), _score(), _sample(3.0, 100.0, 0.0, 50.0, 0.2, 4.0, 0.30), [_juicy()])
    assert out.took_new is False
    assert out.captured is True
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.switch is True
    assert out.sector_id == 2
    assert out.sector_score == pytest.approx(119.5, abs=1e-12)


def test_an_arrived_new_order_does_not_yield():
    out = patrol_yield(_gate(), _score(), _sample(10.0, 8.0, 3.0, 0.0, 0.0, 1.0, 0.80), [_juicy()])
    assert out.took_new is True
    assert out.captured is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(3.0, abs=1e-12)
    assert out.switch is False
    assert out.sector_id is None


def test_a_yaw_home_does_not_yield():
    out = patrol_yield(_gate(), _score(), _sample(100.0, 80.0, 0.0, 50.0, 0.0, 1.0, 0.30), [_juicy()])
    assert out.took_new is False
    assert out.captured is False
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)
    assert out.switch is False


def test_an_empty_candidate_list_stays():
    out = patrol_yield(_gate(), _score(), _sample(3.0, 100.0, 0.0, 50.0, 0.2, 4.0, 0.30), [])
    assert out.captured is True
    assert out.switch is False
    assert out.sector_id is None
