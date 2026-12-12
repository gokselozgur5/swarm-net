"""Unit tests for quadratic aerodynamic drag and rotor climb power model."""

import math
import pytest

from swarm_net.aero_drag import (
    AeroParams,
    GRAVITY,
    climb_power_watts,
    drag_vector_2d,
    quadratic_drag_force,
    thrust_to_weight_ratio,
)


def test_invalid_params_raise() -> None:
    with pytest.raises(ValueError):
        AeroParams(mass_kg=0.0)
    with pytest.raises(ValueError):
        AeroParams(mass_kg=1.5, drag_coeff=-0.1)


def test_quadratic_drag_and_vector() -> None:
    params = AeroParams(mass_kg=2.0, drag_coeff=1.0, frontal_area_m2=0.1, air_density=1.2)
    assert math.isclose(quadratic_drag_force(10.0, params), 6.0, rel_tol=1e-9)
    assert drag_vector_2d(0.0, 0.0, params) == (0.0, 0.0)
    fx, fy = drag_vector_2d(3.0, 4.0, params)
    assert math.isclose(math.hypot(fx, fy), quadratic_drag_force(5.0, params), rel_tol=1e-9)
    assert fx < 0 and fy < 0


def test_thrust_to_weight_and_climb_power() -> None:
    params = AeroParams(mass_kg=2.0)
    assert math.isclose(thrust_to_weight_ratio(2.0 * GRAVITY, params), 1.0, rel_tol=1e-9)
    p_hover = climb_power_watts(0.0, 0.0, params)
    p_climb = climb_power_watts(3.0, 0.0, params)
    p_fast = climb_power_watts(0.0, 12.0, params)
    assert p_hover > 0.0
    assert p_climb > p_hover
    assert p_fast > p_hover


def test_non_finite_inputs_raise() -> None:
    with pytest.raises(ValueError):
        AeroParams(mass_kg=float("nan"))
    with pytest.raises(ValueError):
        AeroParams(mass_kg=float("inf"))
    params = AeroParams(mass_kg=2.0)
    with pytest.raises(ValueError):
        climb_power_watts(float("nan"), 0.0, params)
    with pytest.raises(ValueError):
        climb_power_watts(0.0, float("nan"), params)


def test_quadratic_drag_rejects_non_finite_speed() -> None:
    params = AeroParams(mass_kg=1.2)
    assert quadratic_drag_force(10.0, params) == 5.1450000000000005
    with pytest.raises(ValueError):
        quadratic_drag_force(float("nan"), params)


def test_thrust_to_weight_rejects_non_finite_thrust() -> None:
    params = AeroParams(mass_kg=1.2)
    assert thrust_to_weight_ratio(20.0, params) == 1.6995270216298806
    with pytest.raises(ValueError):
        thrust_to_weight_ratio(float("nan"), params)
