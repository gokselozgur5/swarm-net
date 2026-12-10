"""Parity tests for a sector switch only when the extra step arrives."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_berth import BerthInput, patrol_berth
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(target_x, next_x, next_y, home_y, soc, press_dt):
    return BerthInput(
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


def test_a_short_new_leg_does_not_switch():
    out = patrol_berth(_gate(), _score(), _sample(10.0, 8.0, 10.0, 0.0, 0.80, 1.0), [_juicy()])
    assert out.took_new is True
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.captured is False
    assert out.switch is False


def test_arriving_on_the_new_order_switches():
    out = patrol_berth(_gate(), _score(), _sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0), [_juicy()])
    assert out.took_new is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(10.0, abs=1e-12)
    assert out.captured is True
    assert out.switch is True
    assert out.sector_id == 2
    assert out.sector_score == pytest.approx(119.5, abs=1e-12)


def test_arriving_on_the_old_leg_switches():
    out = patrol_berth(_gate(), _score(), _sample(10.0, 100.0, 0.0, 50.0, 0.30, 1.0), [_juicy()])
    assert out.took_new is False
    assert out.x_m == pytest.approx(10.0, abs=1e-12)
    assert out.captured is True
    assert out.switch is True
    assert out.sector_id == 2


def test_a_hold_does_not_switch():
    out = patrol_berth(_gate(), _score(), _sample(100.0, 80.0, 0.0, 50.0, 0.30, 0.0), [_juicy()])
    assert out.captured is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.switch is False


def test_an_empty_arrival_stays():
    out = patrol_berth(_gate(), _score(), _sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0), [])
    assert out.captured is True
    assert out.switch is False
    assert out.sector_id is None
