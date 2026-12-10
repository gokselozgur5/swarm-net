"""Parity tests for yawing home only when the step switched."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_quit import QuitInput, patrol_quit
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(target_x, next_x, next_y, home_y, soc, press_dt, quit_rate):
    return QuitInput(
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
        quit_rate,
        2.0,
        1.0,
        1.0,
        press_dt,
        1.0,
        1.0,
        soc,
        1.0,
    )


def test_a_shortfall_keeps_its_heading_without_a_quit_rate():
    out = patrol_quit(_gate(), _score(), _sample(10.0, 8.0, 10.0, 0.0, 0.80, 1.0, 0.0), [_juicy()])
    assert out.took_new is True
    assert out.switch is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_an_arrival_yaws_toward_home_in_place():
    out = patrol_quit(_gate(), _score(), _sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0, 1.0), [_juicy()])
    assert out.switch is True
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(10.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(1.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 + 1.0, abs=1e-12)


def test_a_hold_does_not_yaw():
    out = patrol_quit(_gate(), _score(), _sample(100.0, 80.0, 0.0, 50.0, 0.30, 1.0, 0.0), [_juicy()])
    assert out.switch is False
    assert out.x_m == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_zero_quit_rate_on_an_arrival_is_rejected():
    with pytest.raises(ValueError, match="max_rate"):
        patrol_quit(_gate(), _score(), _sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0, 0.0), [_juicy()])
