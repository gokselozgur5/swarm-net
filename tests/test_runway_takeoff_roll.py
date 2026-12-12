import math
import pytest

from swarm_net.runway_takeoff_roll import TakeoffConfig, compute_takeoff_roll


def _base_cfg(**overrides: float) -> TakeoffConfig:
    params = dict(
        mass_kg=12.0,
        thrust_n=45.0,
        wing_area_m2=0.65,
        cl_max=1.4,
        air_density_kg_m3=1.225,
        rolling_friction=0.03,
        headwind_mps=0.0,
        slope_rad=0.0,
        runway_length_m=120.0,
    )
    params.update(overrides)
    return TakeoffConfig(**params)


def test_nominal_takeoff_is_safe() -> None:
    res = compute_takeoff_roll(_base_cfg())
    assert res.is_safe
    assert res.ground_roll_m > 0.0
    assert res.margin_m > 0.0


def test_headwind_reduces_ground_roll() -> None:
    calm = compute_takeoff_roll(_base_cfg())
    windy = compute_takeoff_roll(_base_cfg(headwind_mps=5.0))
    assert windy.ground_roll_m < calm.ground_roll_m
    assert windy.ground_roll_m == pytest.approx(19.839519988399672)


def test_headwind_above_liftoff_airspeed_is_rejected() -> None:
    equal = compute_takeoff_roll(_base_cfg(headwind_mps=16.709946464068192))
    assert equal.ground_roll_m == 0.0
    with pytest.raises(ValueError, match="headwind_mps must not exceed liftoff airspeed"):
        compute_takeoff_roll(_base_cfg(headwind_mps=17.709946464068192))


def test_rejects_invalid_and_insufficient_thrust() -> None:
    with pytest.raises(ValueError, match="mass_kg"):
        compute_takeoff_roll(_base_cfg(mass_kg=math.nan))
    with pytest.raises(ValueError, match="insufficient thrust"):
        compute_takeoff_roll(_base_cfg(thrust_n=1.0))
