import math
import pytest

from swarm_net.crosswind_crab_angle import compute_crab_angle


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        compute_crab_angle(float("nan"), 10.0, 2.0, 0.0)
    with pytest.raises(ValueError):
        compute_crab_angle(0.0, 0.0, 2.0, 0.0)
    with pytest.raises(ValueError):
        compute_crab_angle(0.0, 10.0, -1.0, 0.0)


def test_zero_wind_and_tailwind() -> None:
    calm = compute_crab_angle(0.5, 20.0, 0.0, 0.0)
    assert not calm.clamped
    assert math.isclose(calm.crab_angle_rad, 0.0, abs_tol=1e-12)
    assert math.isclose(calm.ground_speed_mps, 20.0, abs_tol=1e-12)

    tail = compute_crab_angle(0.0, 20.0, 5.0, 0.0)
    assert math.isclose(tail.ground_speed_mps, 25.0, abs_tol=1e-12)


def test_pure_crosswind_and_clamp() -> None:
    res = compute_crab_angle(0.0, 20.0, 10.0, math.pi / 2)
    assert not res.clamped
    assert math.isclose(res.crab_angle_rad, math.asin(-0.5), abs_tol=1e-12)
    assert math.isclose(res.ground_speed_mps, math.sqrt(300.0), abs_tol=1e-12)

    clamped = compute_crab_angle(0.0, 10.0, 15.0, math.pi / 2)
    assert clamped.clamped
    assert math.isclose(clamped.crab_angle_rad, -math.pi / 2, abs_tol=1e-12)
    assert math.isclose(clamped.ground_speed_mps, 0.0, abs_tol=1e-12)


def test_zero_wind_keeps_course() -> None:
    calm_pos = compute_crab_angle(0.1, 20.0, 0.0, 0.0)
    assert calm_pos.heading_rad == 0.1
    assert calm_pos.crab_angle_rad == 0.0

    calm_neg = compute_crab_angle(-0.1, 20.0, 0.0, 1.0)
    assert calm_neg.heading_rad == -0.1

    at_pi = compute_crab_angle(math.pi, 20.0, 0.0, 0.0)
    assert at_pi.heading_rad == -math.pi

    cross = compute_crab_angle(0.0, 20.0, 5.0, math.pi / 2)
    assert cross.heading_rad != 0.0


def test_heading_wraps_next_float_below_neg_pi() -> None:
    below = math.nextafter(-math.pi, -math.inf)
    wrapped = compute_crab_angle(below, 20.0, 0.0, 0.0).heading_rad
    assert -math.pi <= wrapped < math.pi
    assert compute_crab_angle(-math.pi, 20.0, 0.0, 0.0).heading_rad == -math.pi
