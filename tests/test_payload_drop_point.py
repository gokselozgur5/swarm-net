"""Unit tests for swarm_net.payload_drop_point."""

import math
import pytest
from swarm_net.payload_drop_point import (
    DropConfig,
    DropState,
    compute_time_of_fall,
    solve_drop_point,
)


def test_vacuum_drop_matches_analytic_kinematics() -> None:
    cfg = DropConfig(gravity_mps2=9.8, linear_drag_per_s=0.0)
    st = DropState(
        uav_pos_m=(0.0, 0.0),
        uav_vel_mps=(20.0, 0.0),
        wind_vel_mps=(5.0, -2.0),
        altitude_m=19.6,
    )
    sol = solve_drop_point(st, (100.0, 0.0), cfg)
    assert math.isclose(sol.time_of_fall_s, 2.0, abs_tol=1e-9)
    assert math.isclose(sol.lead_distance_m[0], 40.0, abs_tol=1e-9)
    assert math.isclose(sol.release_point_m[0], 60.0, abs_tol=1e-9)


def test_linear_drag_increases_fall_time_and_wind_drift() -> None:
    cfg = DropConfig(gravity_mps2=9.80665, linear_drag_per_s=0.2)
    st = DropState(
        uav_pos_m=(10.0, 20.0),
        uav_vel_mps=(15.0, 0.0),
        wind_vel_mps=(0.0, 5.0),
        altitude_m=50.0,
    )
    sol = solve_drop_point(st, (50.0, 50.0), cfg)
    t_vac = math.sqrt(2.0 * 50.0 / 9.80665)
    assert sol.time_of_fall_s > t_vac
    assert sol.impact_point_m[1] > 20.0


def test_time_of_fall_rejects_nan_drag() -> None:
    altitude_m = 80.0
    gravity_mps2 = 9.80665
    assert compute_time_of_fall(altitude_m, gravity_mps2, 0.1) == pytest.approx(
        4.330478161716262
    )
    assert compute_time_of_fall(altitude_m, gravity_mps2, 0.0) == pytest.approx(
        4.0392399542051045
    )
    with pytest.raises(ValueError, match="drag must be finite"):
        compute_time_of_fall(altitude_m, gravity_mps2, float("nan"))


def test_time_of_fall_rejects_nan_altitude() -> None:
    gravity_mps2 = 9.80665
    drag = 0.0
    assert compute_time_of_fall(80.0, gravity_mps2, drag) == pytest.approx(
        4.0392399542051045
    )
    assert math.isinf(compute_time_of_fall(float("inf"), gravity_mps2, drag))
    with pytest.raises(ValueError, match="altitude_m must be finite"):
        compute_time_of_fall(float("nan"), gravity_mps2, drag)


def test_time_of_fall_rejects_nan_gravity() -> None:
    altitude_m = 80.0
    drag = 0.0
    assert compute_time_of_fall(altitude_m, 9.80665, drag) == pytest.approx(
        4.0392399542051045
    )
    with pytest.raises(ValueError, match="gravity_mps2 must be finite"):
        compute_time_of_fall(altitude_m, float("inf"), drag)
    with pytest.raises(ValueError, match="gravity_mps2 must be finite"):
        compute_time_of_fall(altitude_m, float("nan"), drag)


def test_time_of_fall_rejects_negative_infinite_gravity() -> None:
    altitude_m = 80.0
    drag = 0.0
    assert compute_time_of_fall(altitude_m, 9.80665, drag) == pytest.approx(
        4.0392399542051045
    )
    with pytest.raises(ValueError, match="gravity_mps2 must be finite"):
        compute_time_of_fall(altitude_m, float("-inf"), drag)


def test_time_of_fall_rejects_positive_infinite_drag() -> None:
    altitude_m = 80.0
    gravity_mps2 = 9.80665
    assert compute_time_of_fall(altitude_m, gravity_mps2, 0.1) == pytest.approx(
        4.330478161716262
    )
    assert compute_time_of_fall(altitude_m, gravity_mps2, 0.0) == pytest.approx(
        4.0392399542051045
    )
    with pytest.raises(ValueError, match="drag must be finite"):
        compute_time_of_fall(altitude_m, gravity_mps2, float("inf"))


def test_time_of_fall_rejects_negative_infinite_drag() -> None:
    altitude_m = 80.0
    gravity_mps2 = 9.80665
    assert compute_time_of_fall(altitude_m, gravity_mps2, 0.1) == pytest.approx(
        4.330478161716262
    )
    assert compute_time_of_fall(altitude_m, gravity_mps2, 0.0) == pytest.approx(
        4.0392399542051045
    )
    with pytest.raises(ValueError, match="drag must be finite"):
        compute_time_of_fall(altitude_m, gravity_mps2, float("-inf"))


def test_time_of_fall_rejects_negative_drag() -> None:
    altitude_m = 80.0
    gravity_mps2 = 9.80665
    assert compute_time_of_fall(altitude_m, gravity_mps2, 0.1) == pytest.approx(
        4.330478161716262
    )
    assert compute_time_of_fall(altitude_m, gravity_mps2, 0.0) == pytest.approx(
        4.0392399542051045
    )
    with pytest.raises(ValueError, match="drag must be non-negative"):
        compute_time_of_fall(altitude_m, gravity_mps2, -0.1)


def test_rejects_invalid_inputs() -> None:
    cfg = DropConfig()
    bad_alt = DropState((0.0, 0.0), (10.0, 0.0), (0.0, 0.0), 0.0)
    with pytest.raises(ValueError, match="NonPositiveAltitude"):
        solve_drop_point(bad_alt, (0.0, 0.0), cfg)
    nan_st = DropState((0.0, 0.0), (10.0, 0.0), (0.0, 0.0), float("nan"))
    with pytest.raises(ValueError, match="NonFiniteInput"):
        solve_drop_point(nan_st, (0.0, 0.0), cfg)
    ok_st = DropState((0.0, 0.0), (10.0, 0.0), (0.0, 0.0), 10.0)
    with pytest.raises(ValueError, match="NonPositiveGravity"):
        solve_drop_point(ok_st, (0.0, 0.0), DropConfig(gravity_mps2=0.0))
