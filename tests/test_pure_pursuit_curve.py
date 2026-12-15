"""Unit tests for 2D Pure Pursuit curvature and lookahead path tracker."""

import math
import pytest
from swarm_net.pure_pursuit_curve import PurePursuitConfig, compute_pure_pursuit


def test_straight_path_zero_curvature() -> None:
    cfg = PurePursuitConfig()
    path = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)]
    cmd = compute_pure_pursuit((0.0, 0.0), 0.0, 4.0, path, cfg)
    assert math.isclose(cmd.lookahead_distance_m, 4.0, abs_tol=1e-9)
    assert math.isclose(cmd.curvature_rad_per_m, 0.0, abs_tol=1e-9)
    assert math.isclose(cmd.lookahead_point[0], 4.0, abs_tol=1e-9)


def test_left_offset_positive_curvature_and_yaw_rate() -> None:
    cfg = PurePursuitConfig()
    path = [(0.0, 2.0), (10.0, 2.0)]
    cmd = compute_pure_pursuit((0.0, 0.0), 0.0, 4.0, path, cfg)
    assert cmd.curvature_rad_per_m > 0.0
    assert cmd.yaw_rate_rad_s > 0.0


def test_guards_empty_path_and_invalid_inputs() -> None:
    cfg = PurePursuitConfig()
    with pytest.raises(ValueError, match="empty"):
        compute_pure_pursuit((0.0, 0.0), 0.0, 1.0, [], cfg)
    with pytest.raises(ValueError, match="pose"):
        compute_pure_pursuit((math.nan, 0.0), 0.0, 1.0, [(1.0, 0.0)], cfg)
    with pytest.raises(ValueError, match="speed"):
        compute_pure_pursuit((0.0, 0.0), 0.0, -1.0, [(1.0, 0.0)], cfg)


def test_rejects_non_finite_config_before_clamp() -> None:
    path = [(1.0, 0.0)]
    for cfg in (
        PurePursuitConfig(max_curvature=math.nan),
        PurePursuitConfig(max_lookahead_m=math.inf),
        PurePursuitConfig(base_lookahead_m=math.nan),
        PurePursuitConfig(lookahead_gain_s=math.nan),
    ):
        with pytest.raises(ValueError, match="lookahead or curvature"):
            compute_pure_pursuit((0.0, 0.0), 0.0, 1.0, path, cfg)


def test_rejects_pure_pursuit_segment_at_or_below_length_squared_floor() -> None:
    pos = (0.0, 0.0)
    base = (2.0, 0.0)

    def assert_lookahead_at_path_end(dx: float) -> None:
        cmd = compute_pure_pursuit(pos, 0.0, 0.0, [base, (2.0 + dx, 0.0)])
        assert cmd.lookahead_point == (2.0, 0.0)
        assert cmd.curvature_rad_per_m == 0.0
        assert cmd.yaw_rate_rad_s == 0.0
        assert cmd.lookahead_distance_m == 2.0

    assert_lookahead_at_path_end(0.0)
    assert_lookahead_at_path_end(9.999999999177334e-07)
    assert_lookahead_at_path_end(0.001)

    with pytest.raises(ValueError, match="segment length squared must exceed 1e-12"):
        compute_pure_pursuit(pos, 0.0, 0.0, [base, (2.0 + 9.999999999177332e-07, 0.0)])


def test_pure_pursuit_rejects_distance_inside_floor() -> None:
    pos = (0.0, 0.0)
    heading = 0.0
    speed = 1.0
    cfg = PurePursuitConfig()

    cmd = compute_pure_pursuit(pos, heading, speed, [(0.0, 0.0)], cfg)
    assert cmd.curvature_rad_per_m == 0.0
    assert cmd.yaw_rate_rad_s == 0.0

    with pytest.raises(ValueError, match="lookahead distance squared must exceed 1e-12"):
        compute_pure_pursuit(pos, heading, speed, [(0.0, 1e-6)], cfg)

    cmd = compute_pure_pursuit(pos, heading, speed, [(0.0, 1.0000000000000002e-06)], cfg)
    assert cmd.curvature_rad_per_m == 1.0
    assert cmd.yaw_rate_rad_s == 1.0

    cmd = compute_pure_pursuit(pos, heading, speed, [(0.0, 1.0)], cfg)
    assert cmd.curvature_rad_per_m == 1.0
    assert cmd.yaw_rate_rad_s == 1.0