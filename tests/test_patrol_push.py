"""Parity tests for one more step along the order that left home."""

import math

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_push import PushInput, patrol_push
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt, nest_dt, depart_x, depart_dt, push_dt):
    return PushInput(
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
        push_dt,
        1.0,
        0.80,
        1.0,
    )


def test_a_short_outbound_leg_takes_one_more_step():
    out = patrol_push(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 1.0), [_juicy()])
    assert out.departed is True
    assert out.x_m == pytest.approx(16.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(2.0 - math.pi / 2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_refused_leg_stays_on_home():
    out = patrol_push(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0), [_juicy()])
    assert out.departed is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 3.0, abs=1e-12)


def test_a_shortfall_stays_and_accepts_a_zero_push():
    out = patrol_push(_gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0, 18.0, 0.0, 0.0), [_juicy()])
    assert out.departed is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2, abs=1e-12)


def test_a_zero_push_on_a_live_leg_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_push(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 0.0), [_juicy()])
