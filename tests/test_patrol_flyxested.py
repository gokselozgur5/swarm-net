"""Parity tests for the hand of the snapped flyx station."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_flyxested import FlyxestedInput, patrol_flyxested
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
    flue_x,
    flue_dt,
    fluid_dt,
    flute_dt,
    fly_x,
    fly_dt,
    flying_dt,
    flyover_dt,
    flyway_x,
    flyway_dt,
    flywire_dt,
    flywolf_dt,
    flywort_x,
    flywort_dt,
    flywoven_dt,
    flywright_dt,
    flywrong_x,
    flywrong_dt,
    flywrung_dt,
    flywrye_dt,
    flyx_x,
    flyx_dt,
    flyxer_dt,
    flyxest_dt,
    haul=1.0,
    inch=1.0,
    nest=1.0,
    depart=1.0,
    push=1.0,
    alight=1.0,
):
    return FlyxestedInput(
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
        flue_x,
        0.0,
        fly_x,
        0.0,
        flyway_x,
        0.0,
        flywort_x,
        0.0,
        flywrong_x,
        0.0,
        flyx_x,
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
        flue_dt,
        fluid_dt,
        flute_dt,
        fly_dt,
        flying_dt,
        flyover_dt,
        flyway_dt,
        flywire_dt,
        flywolf_dt,
        flywort_dt,
        flywoven_dt,
        flywright_dt,
        flywrong_dt,
        flywrung_dt,
        flywrye_dt,
        flyx_dt,
        flyxer_dt,
        flyxest_dt,
        1.0,
        0.80,
        1.0,
    )


def test_a_snapped_order_hands_the_station():
    out = patrol_flyxested(
        _gate(),
        _score(),
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0, 1.0, 108.0, 1.0, 1.0, 1.0
        ),
        [_juicy()],
    )
    assert out.flyxed is True
    assert out.switch is True
    assert out.sector_id == 2
    assert out.x_m == pytest.approx(108.0, abs=1e-12)
    assert out.score == pytest.approx(119.5, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)


def test_a_leg_that_does_not_fit_does_not_hand():
    out = patrol_flyxested(
        _gate(),
        _score(),
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0
        ),
        [_juicy()],
    )
    assert out.flyxed is False
    assert out.switch is False
    assert out.sector_id is None
    assert out.x_m == pytest.approx(98.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(0.0, abs=1e-12)


def test_a_refused_hand_does_not_hand():
    out = patrol_flyxested(
        _gate(),
        _score(),
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0, 88.0, 0.0, 0.0, 0.0, 98.0, 0.0, 0.0, 0.0, 108.0, 0.0, 0.0, 0.0
        ),
        [_juicy()],
    )
    assert out.flyxed is False
    assert out.switch is False
    assert out.sector_id is None
    assert out.x_m == pytest.approx(68.0, abs=1e-12)


def test_a_shortfall_does_not_hand_a_station():
    out = patrol_flyxested(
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
            58.0,
            0.0,
            0.0,
            0.0,
            68.0,
            0.0,
            0.0,
            0.0,
            78.0,
            0.0,
            0.0,
            0.0,
            88.0,
            0.0,
            0.0,
            0.0,
            98.0,
            0.0,
            0.0,
            0.0,
            108.0,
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
    assert out.flyxed is False
    assert out.switch is False
    assert out.sector_id is None
    assert out.y_m == pytest.approx(8.0, abs=1e-12)


def test_a_zero_flyxest_on_a_live_remainder_is_rejected():
    with pytest.raises(ValueError, match="dt_s"):
        patrol_flyxested(
            _gate(),
            _score(),
            _sample(
                2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0, 1.0, 108.0, 1.0, 1.0, 0.0
            ),
            [_juicy()],
        )
