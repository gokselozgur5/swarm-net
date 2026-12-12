"""Unit tests for coordinated_turn_bank."""

import math
import pytest

from swarm_net.coordinated_turn_bank import GRAVITY_MPS2, TurnConfig, compute_coordinated_turn


def test_level_flight_metrics():
    res = compute_coordinated_turn(TurnConfig(20.0, 0.0, 0.7))
    assert res.bank_angle_rad == 0.0
    assert math.isinf(res.turn_radius_m)
    assert math.isclose(res.load_factor_g, 1.0)
    assert math.isclose(res.stall_speed_multiplier, 1.0)


def test_coordinated_turn_physics_and_clamp():
    res = compute_coordinated_turn(TurnConfig(25.0, 0.2, 0.5))
    expected_bank = math.atan(25.0 * 0.2 / GRAVITY_MPS2)
    assert math.isclose(res.bank_angle_rad, expected_bank)
    assert math.isclose(res.load_factor_g, 1.0 / math.cos(expected_bank))
    assert math.isclose(res.stall_speed_multiplier, math.sqrt(res.load_factor_g))

    clamped = compute_coordinated_turn(TurnConfig(50.0, 1.0, 0.5))
    assert math.isclose(clamped.bank_angle_rad, 0.5)


@pytest.mark.parametrize(
    "cfg",
    [
        TurnConfig(0.0, 0.1, 0.5),
        TurnConfig(math.nan, 0.1, 0.5),
        TurnConfig(20.0, math.inf, 0.5),
        TurnConfig(20.0, 0.1, 1.6),
    ],
)
def test_rejects_invalid_inputs(cfg):
    with pytest.raises(ValueError):
        compute_coordinated_turn(cfg)


def test_tiny_turn_tangent_is_rejected():
    cfg = lambda rate: TurnConfig(airspeed_mps=10.0, turn_rate_rps=rate, max_bank_rad=math.pi / 4)
    assert math.isinf(compute_coordinated_turn(cfg(0.0)).turn_radius_m)
    assert compute_coordinated_turn(cfg(1e-12)).turn_radius_m == 10000000000000.0
    for rate in (1e-13, -1e-13):
        with pytest.raises(ValueError, match="turn tangent must be at least 1e-12"):
            compute_coordinated_turn(cfg(rate))
