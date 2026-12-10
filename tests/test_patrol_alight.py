"""Parity tests for snapping the short remainder onto the outbound order."""

import math

import pytest

from swarm_net.patrol_alight import AlightInput, patrol_alight
from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt, nest_dt, depart_x, depart_dt, push_dt, alight_dt):
    return AlightInput(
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
        alight_dt,
        1.0,
        0.80,
        1.0,
    )


def test_a_short_remainder_snaps_onto_the_order():
    out = patrol_alight(
        _gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 1.0, 1.0), [_juicy()]
    )
    assert out.departed is True
    assert out.x_m == pytest.approx(18.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(2.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(2.0 - math.pi / 2, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_refused_leg_stays_on_home():
    out = patrol_alight(
        _gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0), [_juicy()]
    )
    assert out.departed is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(math.pi / 2 - 3.0, abs=1e-12)


def test_a_shortfall_stays_and_accepts_a_zero_alight():
    out = patrol_alight(
        _gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0, 18.0, 0.0, 0.0, 0.0), [_juicy()]
    )
    assert out.departed is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)


def test_a_zero_alight_on_a_live_remainder_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_alight(
            _gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 1.0, 0.0), [_juicy()]
        )
