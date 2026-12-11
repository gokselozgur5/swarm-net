"""Parity tests for leaving the claimed station on the next order."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_onward import OnwardInput, patrol_onward
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(press_dt, onward_x, onward_dt, haul=1.0, inch=1.0, nest=1.0, depart=1.0, push=1.0, alight=1.0, depart_x=18.0):
    return OnwardInput(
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


def test_a_fitting_order_leaves_the_claimed_station():
    out = patrol_onward(_gate(), _score(), _sample(2.0, 28.0, 1.0), [_juicy()])
    assert out.onward is True
    assert out.x_m == pytest.approx(22.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(6.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_an_onward_order_that_spends_the_return_reserve_stays():
    out = patrol_onward(_gate(), _score(), _sample(2.0, 400.0, 1.0), [_juicy()])
    assert (out.onward, out.x_m, out.y_m) == (
        False,
        pytest.approx(18.0, abs=1e-12),
        pytest.approx(0.0, abs=1e-12),
    )


def test_a_leg_that_does_not_fit_stays_on_the_station():
    out = patrol_onward(_gate(), _score(), _sample(2.0, 608.0, 0.0), [_juicy()])
    assert out.onward is False
    assert out.x_m == pytest.approx(18.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_shortfall_stays_out_and_accepts_a_zero_onward():
    out = patrol_onward(
        _gate(),
        _score(),
        _sample(1.0, 28.0, 0.0, haul=0.0, inch=0.0, nest=0.0, depart=0.0, push=0.0, alight=0.0),
        [_juicy()],
    )
    assert out.onward is False
    assert out.x_m == pytest.approx(8.0, abs=1e-12)
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)


def test_an_exact_station_does_not_keep_a_residual_distance():
    out = patrol_onward(
        _gate(), _score(), _sample(2.0, 28.0, 1.0, alight=1.9, depart_x=16.5), [_juicy()]
    )
    assert (out.onward, out.x_m, out.y_m, out.remaining_m) == (True, 20.5, 0.0, 7.5)
    assert out.speed_mps == 4.0
    assert out.applied_rad == 0.0
    assert out.heading_rad == 0.0


def test_a_shorter_alight_locks_the_pose_already_returned():
    out = patrol_onward(
        _gate(), _score(), _sample(2.0, 28.0, 1.0, alight=1.0, depart_x=16.5), [_juicy()]
    )
    assert (out.onward, out.x_m, out.y_m, out.remaining_m) == (True, 20.5, 0.0, 7.5)


def test_a_zero_onward_tick_on_a_fitting_order_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_onward(_gate(), _score(), _sample(2.0, 28.0, 0.0), [_juicy()])
