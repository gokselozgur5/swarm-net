import math
import pytest

from swarm_net.carrot_chasing_path import (
    CarrotChasingConfig,
    Point2D,
    compute_carrot_chasing,
    wrap_angle_pi,
)


def _cfg() -> CarrotChasingConfig:
    return CarrotChasingConfig(lookahead_dist=2.0, yaw_gain=1.5, max_yaw_rate=1.0)


def test_on_path_tracking_and_clamped_carrot() -> None:
    out = compute_carrot_chasing(
        Point2D(1.0, 0.0), 0.0, Point2D(0.0, 0.0), Point2D(2.5, 0.0), _cfg()
    )
    assert out.carrot_point.x == pytest.approx(2.5)
    assert out.yaw_rate_cmd == pytest.approx(0.0)
    assert out.cross_track_error == pytest.approx(0.0)


def test_cross_track_and_yaw_saturation() -> None:
    out = compute_carrot_chasing(
        Point2D(0.0, 2.0), -math.pi / 2.0, Point2D(0.0, 0.0), Point2D(10.0, 0.0), _cfg()
    )
    assert 0.0 < out.yaw_rate_cmd <= 1.0
    assert out.cross_track_error == pytest.approx(-2.0)


def test_error_guards() -> None:
    p, end = Point2D(0.0, 0.0), Point2D(5.0, 0.0)
    with pytest.raises(ValueError, match="Non-finite"):
        compute_carrot_chasing(Point2D(math.nan, 0.0), 0.0, p, end, _cfg())
    with pytest.raises(ValueError, match="Zero-length"):
        compute_carrot_chasing(p, 0.0, p, p, _cfg())
    with pytest.raises(ValueError, match="Invalid config"):
        compute_carrot_chasing(p, 0.0, p, end, CarrotChasingConfig(0.0, 1.5, 1.0))


def test_in_range_carrot_wrap_stays_exact() -> None:
    assert wrap_angle_pi(0.1) == 0.1
    assert wrap_angle_pi(-0.1) == -0.1
    assert wrap_angle_pi(math.pi) == -math.pi
    assert wrap_angle_pi(-math.pi) == -math.pi
    assert wrap_angle_pi(0.1 + 2.0 * math.pi) != 0.1


def test_wrap_angle_pi_rejects_non_finite_and_keeps_branch_cut() -> None:
    assert wrap_angle_pi(math.pi) == -math.pi
    assert wrap_angle_pi(-math.pi) == -math.pi
    assert wrap_angle_pi(0.0) == 0.0
    with pytest.raises(ValueError, match="angle_rad must be finite"):
        wrap_angle_pi(float("nan"))
    with pytest.raises(ValueError, match="angle_rad must be finite"):
        wrap_angle_pi(float("inf"))
