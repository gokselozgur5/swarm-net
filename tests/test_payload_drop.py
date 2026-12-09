"""Unit tests for ballistic wind-compensated payload release calculator."""

import math
import pytest

from swarm_net.payload_drop import ReleasePlan, compute_flight_time, compute_release_point


def test_compute_flight_time_zero_vertical_velocity() -> None:
    t = compute_flight_time(altitude_m=19.6133, gravity_mps2=9.80665)
    assert math.isclose(t, 2.0, rel_tol=1e-6)


def test_compute_flight_time_downward_velocity_reduces_time() -> None:
    t_hover = compute_flight_time(altitude_m=20.0, vertical_vel_mps=0.0)
    t_descend = compute_flight_time(altitude_m=20.0, vertical_vel_mps=5.0)
    assert t_descend < t_hover


def test_compute_flight_time_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        compute_flight_time(altitude_m=0.0)
    with pytest.raises(ValueError):
        compute_flight_time(altitude_m=10.0, gravity_mps2=-9.8)


def test_compute_release_point_compensates_velocity_and_wind() -> None:
    plan = compute_release_point(
        target_xy=(100.0, 50.0),
        drone_vel_xy=(10.0, 0.0),
        wind_vel_xy=(4.0, -2.0),
        altitude_m=19.6133,
        drag_factor=0.25,
    )
    assert isinstance(plan, ReleasePlan)
    assert math.isclose(plan.flight_time_s, 2.0, rel_tol=1e-6)
    assert math.isclose(plan.wind_drift_x, 2.0, rel_tol=1e-6)
    assert math.isclose(plan.wind_drift_y, -1.0, rel_tol=1e-6)
    assert math.isclose(plan.release_x, 78.0, rel_tol=1e-6)
    assert math.isclose(plan.release_y, 51.0, rel_tol=1e-6)


def test_compute_release_point_invalid_drag_factor() -> None:
    with pytest.raises(ValueError):
        compute_release_point((0.0, 0.0), (0.0, 0.0), (0.0, 0.0), 10.0, drag_factor=1.5)


@pytest.mark.parametrize("bad_val", [math.nan, math.inf, -math.inf])
def test_payload_drop_rejects_non_finite_inputs(bad_val: float) -> None:
    with pytest.raises(ValueError):
        compute_flight_time(altitude_m=bad_val)
    with pytest.raises(ValueError):
        compute_flight_time(altitude_m=10.0, vertical_vel_mps=bad_val)
    with pytest.raises(ValueError):
        compute_flight_time(altitude_m=10.0, gravity_mps2=bad_val)
    with pytest.raises(ValueError):
        compute_release_point((bad_val, 0.0), (0.0, 0.0), (0.0, 0.0), 10.0)
    with pytest.raises(ValueError):
        compute_release_point((0.0, 0.0), (0.0, bad_val), (0.0, 0.0), 10.0)
    with pytest.raises(ValueError):
        compute_release_point((0.0, 0.0), (0.0, 0.0), (bad_val, 0.0), 10.0)
