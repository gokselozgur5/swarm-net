"""Parity tests for the closing speed of the outbound step."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_surge import SurgeInput, patrol_surge


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, haul_dt, inch_dt, nest_dt, depart_x, depart_dt, push_dt):
    return SurgeInput(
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


def test_the_outbound_step_closes_at_the_flown_speed():
    out = patrol_surge(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 1.0), [_juicy()])
    assert out.departed is True
    assert out.x_m == pytest.approx(16.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(2.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_refused_leg_closes_at_zero():
    out = patrol_surge(_gate(), _score(), _sample(2.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0), [_juicy()])
    assert out.departed is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_shortfall_closes_at_zero():
    out = patrol_surge(_gate(), _score(), _sample(1.0, 0.0, 0.0, 0.0, 18.0, 0.0, 0.0), [_juicy()])
    assert out.departed is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)
