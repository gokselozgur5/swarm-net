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
