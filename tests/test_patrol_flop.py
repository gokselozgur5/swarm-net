"""Parity tests for snapping the remainder of the order that left the flung station."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_flop import FlopInput, patrol_flop
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


def _sample(
    press_dt,
    onward_x,
    onward_dt,
    extend_dt,
    fetch_dt,
    fire_x,
    fire_dt,
    flash_dt,
    flick_dt,
    flip_x,
    flip_dt,
    flock_dt,
    flop_dt,
    haul=1.0,
    inch=1.0,
    nest=1.0,
    depart=1.0,
    push=1.0,
    alight=1.0,
):
    return FlopInput(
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
        fire_x,
        0.0,
        flip_x,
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
        extend_dt,
        fetch_dt,
        fire_dt,
        flash_dt,
        flick_dt,
        flip_dt,
        flock_dt,
        flop_dt,
        1.0,
        0.80,
        1.0,
    )


def test_the_remainder_off_the_flung_station_snaps_onto_the_order():
    out = patrol_flop(
        _gate(),
        _score(),
        _sample(2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0),
        [_juicy()],
    )
    assert out.flipped is True
    assert out.x_m == pytest.approx(48.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(2.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)


def test_a_leg_that_does_not_fit_stays_on_the_flung_station():
    out = patrol_flop(
        _gate(),
        _score(),
        _sample(2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0),
        [_juicy()],
    )
    assert out.flipped is False
    assert out.x_m == pytest.approx(38.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)


def test_a_shortfall_stays_and_accepts_a_zero_flop():
    out = patrol_flop(
        _gate(),
        _score(),
        _sample(
            1.0,
            28.0,
            0.0,
            0.0,
            0.0,
            38.0,
            0.0,
            0.0,
            0.0,
            48.0,
            0.0,
            0.0,
            0.0,
            haul=0.0,
            inch=0.0,
            nest=0.0,
            depart=0.0,
            push=0.0,
            alight=0.0,
        ),
        [_juicy()],
    )
    assert out.flipped is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)


def test_a_zero_flop_on_a_live_remainder_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_flop(
            _gate(),
            _score(),
            _sample(2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 0.0),
            [_juicy()],
        )
