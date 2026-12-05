"""Unit tests for deterministic RANSAC LiDAR ground plane estimator."""

import math
import pytest

from swarm_net.lidar_ground_plane import (
    LandingThresholds,
    compute_inlier_metrics,
    estimate_ground_plane,
    fit_plane_three_points,
)
from swarm_net.models import Vec3


def test_fit_plane_three_points_upward_normal_and_collinear() -> None:
    """Upward normal is enforced regardless of winding; collinear returns None."""
    p1, p2, p3 = Vec3(0.0, 0.0, 2.0), Vec3(1.0, 0.0, 2.0), Vec3(0.0, 1.0, 2.0)
    plane_ccw = fit_plane_three_points(p1, p2, p3)
    plane_cw = fit_plane_three_points(p1, p3, p2)
    assert plane_ccw is not None and plane_cw is not None
    assert plane_ccw.normal == pytest.approx(Vec3(0.0, 0.0, 1.0))
    assert plane_cw.normal == pytest.approx(Vec3(0.0, 0.0, 1.0))
    assert plane_ccw.d == pytest.approx(-2.0)
    assert plane_ccw.tilt_deg() == pytest.approx(0.0)
    assert fit_plane_three_points(p1, Vec3(1.0, 0.0, 2.0), Vec3(2.0, 0.0, 2.0)) is None


def test_compute_inlier_metrics_filters_outliers_and_computes_rms() -> None:
    """Outliers outside threshold are excluded from inlier RMS calculation."""
    plane = fit_plane_three_points(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0))
    assert plane is not None
    pts = [Vec3(0.0, 0.0, 0.03), Vec3(1.0, 0.0, -0.04), Vec3(2.0, 2.0, 0.5)]
    indices, rms = compute_inlier_metrics(plane, pts, threshold_m=0.05)
    assert indices == [0, 1]
    assert rms == pytest.approx(math.sqrt((0.03**2 + 0.04**2) / 2.0))


def test_validation_rejects_bad_thresholds_and_points() -> None:
    """Invalid thresholds, short clouds, NaNs, and collinear clouds raise."""
    with pytest.raises(ValueError):
        LandingThresholds(inlier_distance_m=0.0)
    with pytest.raises(ValueError):
        LandingThresholds(max_tilt_deg=95.0)
    with pytest.raises(ValueError):
        estimate_ground_plane([Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)])
    with pytest.raises(ValueError):
        estimate_ground_plane([Vec3(0.0, 0.0, math.nan), Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0)])
    with pytest.raises(ValueError):
        estimate_ground_plane([Vec3(float(i), 0.0, 0.0) for i in range(5)])
