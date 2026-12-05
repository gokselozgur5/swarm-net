"""Unit tests for lost-in-space celestial star tracker and Wahba attitude solver."""

import math

import pytest

from swarm_net.star_tracker import (
    StarTrackerConfig,
    angular_distance_rad,
    normalize_vector,
    quaternion_to_matrix,
    radec_to_unit_vector,
    rotate_vector,
    solve_wahba_davenport,
    validate_star_tracker_config,
)


def _quat_from_axis_angle(axis: tuple[float, float, float], angle_rad: float) -> tuple[float, float, float, float]:
    ax = normalize_vector(axis)
    half = 0.5 * angle_rad
    s = math.sin(half)
    return (math.cos(half), ax[0] * s, ax[1] * s, ax[2] * s)


def test_validation_and_vector_helpers() -> None:
    validate_star_tracker_config(StarTrackerConfig())
    with pytest.raises(ValueError):
        validate_star_tracker_config(StarTrackerConfig(angle_tolerance_rad=0.0))
    with pytest.raises(ValueError):
        validate_star_tracker_config(StarTrackerConfig(min_matched_stars=2))
    with pytest.raises(ValueError):
        normalize_vector((0.0, 0.0, 0.0))
    v_eq = radec_to_unit_vector(90.0, 0.0)
    assert v_eq == pytest.approx((0.0, 1.0, 0.0), abs=1e-9)
    assert angular_distance_rad((1.0, 0.0, 0.0), v_eq) == pytest.approx(math.pi / 2.0, abs=1e-9)


def test_davenport_wahba_recovers_arbitrary_rotation() -> None:
    q_true = _quat_from_axis_angle((1.0, -2.0, 0.5), 1.15)
    r_true = quaternion_to_matrix(q_true)
    inertial = [radec_to_unit_vector(10.0, 20.0), radec_to_unit_vector(55.0, -15.0), radec_to_unit_vector(130.0, 40.0)]
    body = [rotate_vector(r_true, r) for r in inertial]
    r_est, q_est = solve_wahba_davenport(body, inertial)
    for row_est, row_true in zip(r_est, r_true):
        assert row_est == pytest.approx(row_true, abs=1e-9)
    assert abs(sum(a * b for a, b in zip(q_est, q_true))) == pytest.approx(1.0, abs=1e-9)
