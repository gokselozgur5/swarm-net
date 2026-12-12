"""Parity tests for the order that leaves the handed flyzzy pose."""

from dataclasses import replace

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_flyzzz import FlyzzzInput, patrol_flyzzz
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)

def _fitting():
    return FlyzzzInput(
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
        28.0,
        0.0,
        38.0,
        0.0,
        48.0,
        0.0,
        58.0,
        0.0,
        68.0,
        0.0,
        78.0,
        0.0,
        88.0,
        0.0,
        98.0,
        0.0,
        108.0,
        0.0,
        118.0,
        0.0,
        128.0,
        0.0,
        138.0,
        0.0,
        148.0,
        0.0,
        158.0,
        0.0,
        168.0,
        0.0,
        178.0,
        0.0,
        188.0,
        0.0,
        198.0,
        0.0,
        208.0,
        0.0,
        218.0,
        0.0,
        228.0,
        0.0,
        238.0,
        0.0,
        248.0,
        0.0,
        258.0,
        0.0,
        268.0,
        0.0,
        278.0,
        0.0,
        288.0,
        0.0,
        298.0,
        0.0,
        308.0,
        0.0,
        318.0,
        0.0,
        328.0,
        0.0,
        338.0,
        0.0,
        348.0,
        0.0,
        358.0,
        0.0,
        368.0,
        0.0,
        378.0,
        0.0,
        388.0,
        0.0,
        398.0,
        0.0,
        408.0,
        0.0,
        417.0,
        0.0,
        419.0,
        0.0,
        421.0,
        0.0,
        423.0,
        0.0,
        425.0,
        0.0,
        427.0,
        0.0,
        429.0,
        0.0,
        431.0,
        0.0,
        433.0,
        0.0,
        435.0,
        0.0,
        437.0,
        0.0,
        439.0,
        0.0,
        441.0,
        0.0,
        443.0,
        0.0,
        445.0,
        0.0,
        447.0,
        0.0,
        449.0,
        0.0,
        451.0,
        0.0,
        453.0,
        0.0,
        455.0,
        0.0,
        457.0,
        0.0,
        459.0,
        0.0,
        461.0,
        0.0,
        463.0,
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
        1.0,
        1.0,
        1.0,
        1.0,
        1.0,
        1.0,
        2.0,
        1.0,
        1.0,
        2.0,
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
        0.80,
        1.0,

    )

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
    flyy_x,
    flyy_dt,
    flyz_x, flyz_dt,
    haul=1.0,
    inch=1.0,
    nest=1.0,
    depart=1.0,
    push=1.0,
    alight=1.0,
):
    return replace(
        _fitting(),
        onward_x_m=onward_x,
        fire_x_m=fire_x,
        flip_x_m=flip_x,
        flue_x_m=flue_x,
        fly_x_m=fly_x,
        flyway_x_m=flyway_x,
        flywort_x_m=flywort_x,
        flywrong_x_m=flywrong_x,
        flyx_x_m=flyx_x,
        flyy_x_m=flyy_x,
        flyz_x_m=flyz_x,
        press_dt_s=press_dt,
        onward_dt_s=onward_dt,
        extend_dt_s=extend_dt,
        fetch_dt_s=fetch_dt,
        fire_dt_s=fire_dt,
        flash_dt_s=flash_dt,
        flick_dt_s=flick_dt,
        flip_dt_s=flip_dt,
        flock_dt_s=flock_dt,
        flop_dt_s=flop_dt,
        flue_dt_s=flue_dt,
        fluid_dt_s=fluid_dt,
        flute_dt_s=flute_dt,
        fly_dt_s=fly_dt,
        flying_dt_s=flying_dt,
        flyover_dt_s=flyover_dt,
        flyway_dt_s=flyway_dt,
        flywire_dt_s=flywire_dt,
        flywolf_dt_s=flywolf_dt,
        flywort_dt_s=flywort_dt,
        flywoven_dt_s=flywoven_dt,
        flywright_dt_s=flywright_dt,
        flywrong_dt_s=flywrong_dt,
        flywrung_dt_s=flywrung_dt,
        flywrye_dt_s=flywrye_dt,
        flyx_dt_s=flyx_dt,
        flyxer_dt_s=flyxer_dt,
        flyxest_dt_s=flyxest_dt,
        flyy_dt_s=flyy_dt,
        flyz_dt_s=flyz_dt,
        haul_dt_s=haul,
        inch_dt_s=inch,
        nest_dt_s=nest,
        depart_dt_s=depart,
        push_dt_s=push,
        alight_dt_s=alight,
    )

def test_a_fitting_leg_leaves_the_handed_station():
    out = patrol_flyzzz(
        _gate(),
        _score(),
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0, 1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 128.0, 1.0
        ),
        [_juicy()],
    )
    assert out.flyzzz is True
    assert out.x_m == pytest.approx(324.0, abs=1e-12)
    assert out.y_m == pytest.approx(0.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(4.0, abs=1e-12)
    assert out.remaining_m == pytest.approx(139.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(4.0, abs=1e-12)
    assert out.heading_rad == pytest.approx(0.0, abs=1e-12)
    assert out.applied_rad == pytest.approx(0.0, abs=1e-12)


def test_a_leg_that_does_not_fit_stays_on_the_flyzzy_pose():
    order = replace(
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0, 1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 128.0, 1.0
        ),
        flyzzz_x_m=608.0,
        flyzzz_dt_s=0.0,
    )
    out = patrol_flyzzz(_gate(), _score(), order, [_juicy()])
    assert out.flyzzz is False
    assert out.x_m == pytest.approx(320.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_return_from_the_flyzzz_point_stays_when_the_pose_return_would_fit():
    order = replace(
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0, 1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 128.0, 1.0
        ),
        flyzzz_x_m=464.0,
    )
    out = patrol_flyzzz(_gate(), _score(), order, [_juicy()])
    assert out.flyzzz is False
    assert out.x_m == pytest.approx(320.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_flyzzy_false_sample_stays_on_the_earlier_pose():
    out = patrol_flyzzz(
        _gate(),
        _score(),
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0, 1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 608.0, 0.0
        ),
        [_juicy()],
    )
    assert out.flyzzz is False
    assert out.x_m == pytest.approx(112.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_refused_hand_stays_on_the_previous_station():
    out = patrol_flyzzz(
        _gate(),
        _score(),
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0, 88.0, 0.0, 0.0, 0.0, 98.0, 0.0, 0.0, 0.0, 108.0, 0.0, 0.0, 0.0, 118.0, 0.0, 128.0, 1.0
        ),
        [_juicy()],
    )
    assert out.flyzzz is False
    assert out.x_m == pytest.approx(68.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_shortfall_stays_and_accepts_a_zero_flyzzz():
    order = replace(
        _sample(
            1.0, 28.0, 0.0, 0.0, 0.0, 38.0, 0.0, 0.0, 0.0, 48.0, 0.0, 0.0, 0.0, 58.0, 0.0, 0.0, 0.0, 68.0, 0.0, 0.0, 0.0, 78.0, 0.0, 0.0, 0.0, 88.0, 0.0, 0.0, 0.0, 98.0, 0.0, 0.0, 0.0, 108.0, 0.0, 0.0, 0.0, 118.0, 0.0, 128.0, 0.0,
            haul=0.0,
            inch=0.0,
            nest=0.0,
            depart=0.0,
            push=0.0,
            alight=0.0,
        ),
        flyzzz_dt_s=0.0,
    )
    out = patrol_flyzzz(_gate(), _score(), order, [_juicy()])
    assert out.flyzzz is False
    assert out.y_m == pytest.approx(8.0, abs=1e-12)
    assert out.speed_mps == pytest.approx(0.0, abs=1e-12)
    assert out.closure_mps == pytest.approx(0.0, abs=1e-12)


def test_a_zero_flyzzz_on_a_fitting_leg_is_rejected():
    order = replace(
        _sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0, 1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0, 1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 128.0, 1.0
        ),
        flyzzz_dt_s=0.0,
    )
    with pytest.raises(ValueError, match="dt_s"):
        patrol_flyzzz(_gate(), _score(), order, [_juicy()])
