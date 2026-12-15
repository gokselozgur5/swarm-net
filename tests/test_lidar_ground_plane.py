"""Unit tests for deterministic RANSAC LiDAR ground plane estimator."""

import math
import pytest

from swarm_net.lidar_ground_plane import (
    LandingThresholds,
    PlaneModel,
    compute_inlier_metrics,
    estimate_ground_plane,
    evaluate_landing_site,
    fit_plane_three_points,
    refine_plane_inliers,
)
from swarm_net.models import Vec3


def test_fit_plane_three_points_upward_normal_and_collinear() -> None:
    """Upward normal is enforced regardless of winding; collinear returns None."""
    p1, p2, p3 = Vec3(0.0, 0.0, 2.0), Vec3(1.0, 0.0, 2.0), Vec3(0.0, 1.0, 2.0)
    plane_ccw = fit_plane_three_points(p1, p2, p3)
    plane_cw = fit_plane_three_points(p1, p3, p2)
    assert plane_ccw is not None and plane_cw is not None
    assert plane_ccw.normal.z == pytest.approx(1.0)
    assert plane_cw.normal.z == pytest.approx(1.0)
    assert plane_ccw.d == pytest.approx(-2.0)
    assert plane_ccw.tilt_deg() == pytest.approx(0.0)
    assert fit_plane_three_points(p1, Vec3(1.0, 0.0, 2.0), Vec3(2.0, 0.0, 2.0)) is None


def test_fit_plane_three_points_rejects_plane_normal_below_1e_9() -> None:
    """Norm in (0, 1e-9) raises; zero norm is None; at and above threshold fit upward."""
    p1, p2 = Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)
    assert fit_plane_three_points(p1, p2, Vec3(2.0, 0.0, 0.0)) is None
    with pytest.raises(ValueError, match="plane normal must be at least 1e-9"):
        fit_plane_three_points(p1, p2, Vec3(2.0, 9.99999999999e-10, 0.0))
    plane_at = fit_plane_three_points(p1, p2, Vec3(2.0, 1e-9, 0.0))
    assert plane_at is not None
    assert plane_at.normal == Vec3(0.0, 0.0, 0.9999999999999999)
    assert plane_at.d == 0.0
    assert plane_at.tilt_deg() == 8.537736462515939e-07
    plane_above = fit_plane_three_points(p1, p2, Vec3(2.0, 1.000001e-9, 0.0))
    assert plane_above is not None
    assert plane_above.normal == Vec3(0.0, 0.0, 1.0)
    assert plane_above.d == 0.0
    assert plane_above.tilt_deg() == 0.0


def test_inlier_rms_reports_equal_distance() -> None:
    """Equal absolute inlier distances yield exact RMS, not sqrt drift."""
    plane = PlaneModel(Vec3(0.0, 0.0, 1.0), 0.0)
    ten_low = [Vec3(0.0, 0.0, 0.1) for _ in range(10)]
    indices, rms = compute_inlier_metrics(plane, ten_low, threshold_m=1.0)
    assert len(indices) == 10
    assert rms == 0.1

    ten_high = [Vec3(0.0, 0.0, 3.7) for _ in range(10)]
    indices, rms = compute_inlier_metrics(plane, ten_high, threshold_m=4.0)
    assert len(indices) == 10
    assert rms == 3.7

    one_pt = [Vec3(0.0, 0.0, 0.1)]
    indices, rms = compute_inlier_metrics(plane, one_pt, threshold_m=1.0)
    assert len(indices) == 1
    assert rms == 0.1

    mixed = [Vec3(0.0, 0.0, 0.1), Vec3(0.0, 0.0, 0.2)]
    indices, rms = compute_inlier_metrics(plane, mixed, threshold_m=1.0)
    assert len(indices) == 2
    assert rms == 0.15811388300841897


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


def _planar_grid(slope_deg: float = 0.0, jitter: float = 0.0) -> list[Vec3]:
    tan_a = math.tan(math.radians(slope_deg))
    pts: list[Vec3] = []
    for ix in range(-2, 3):
        for iy in range(-2, 3):
            dz = jitter if (ix + iy) % 2 == 0 else -jitter
            pts.append(Vec3(float(ix), float(iy), float(ix) * tan_a + dz))
    return pts


def test_estimate_ground_plane_deterministic_with_outliers() -> None:
    """Seeded RANSAC ignores bush/rock outliers and is repeatable."""
    pts = _planar_grid(0.0) + [Vec3(float(i), 0.0, 2.5) for i in range(5)]
    est_a = estimate_ground_plane(pts, LandingThresholds(seed=7))
    est_b = estimate_ground_plane(pts, LandingThresholds(seed=7))
    assert est_a == est_b
    assert est_a.safe_to_land is True
    assert est_a.inlier_count == 25
    assert est_a.tilt_deg == pytest.approx(0.0, abs=1e-6)


def test_estimate_ground_plane_slope_safe_and_excessive_tilt() -> None:
    """Gentle 8 deg slope passes; steep 22 deg slope is rejected."""
    gentle = estimate_ground_plane(_planar_grid(8.0))
    steep = estimate_ground_plane(_planar_grid(22.0))
    assert gentle.safe_to_land is True
    assert gentle.tilt_deg == pytest.approx(8.0, abs=0.1)
    assert steep.safe_to_land is False
    assert steep.rejection_reason == "excessive_tilt"
    assert steep.tilt_deg == pytest.approx(22.0, abs=0.1)


def test_estimate_ground_plane_rejects_roughness_and_low_inliers() -> None:
    """Excessive surface roughness or sparse inliers mark site unsafe."""
    rough_pts = _planar_grid(0.0, jitter=0.05)
    rough_cfg = LandingThresholds(inlier_distance_m=0.15, max_roughness_m=0.03)
    rough_est = estimate_ground_plane(rough_pts, rough_cfg)
    assert rough_est.safe_to_land is False
    assert rough_est.rejection_reason == "excessive_roughness"
    assert rough_est.roughness_rms_m == pytest.approx(0.05, abs=1e-3)

    cluttered = _planar_grid(0.0)[:15] + [
        Vec3(float(i), float((i * 3) % 5), 1.5 + ((i * 7) % 5) * 0.8) for i in range(15)
    ]
    sparse_est = estimate_ground_plane(cluttered, LandingThresholds(min_inlier_ratio=0.7))
    assert sparse_est.safe_to_land is False
    assert sparse_est.rejection_reason == "insufficient_inliers"


def test_refine_plane_inliers_handles_short_and_tilted_clouds() -> None:
    """TLS refinement rejects <3 points and recovers tilted plane normal."""
    assert refine_plane_inliers([Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)]) is None
    refined = refine_plane_inliers(_planar_grid(10.0, jitter=0.005))
    assert refined is not None
    assert refined.normal.z >= 0.0
    assert refined.tilt_deg() == pytest.approx(10.0, abs=0.5)


def test_tilt_deg_rejects_non_finite_normal_z() -> None:
    """Non-finite normal z raises; upward stays 0 deg and horizontal stays 90."""
    assert PlaneModel(Vec3(0.0, 0.0, 1.0), 0.0).tilt_deg() == pytest.approx(0.0)
    assert PlaneModel(Vec3(1.0, 0.0, 0.0), 0.0).tilt_deg() == pytest.approx(90.0)
    with pytest.raises(ValueError, match="plane normal z must be finite"):
        PlaneModel(Vec3(0.0, 0.0, float("nan")), 0.0).tilt_deg()


def test_evaluate_landing_site_rejects_non_finite_roughness() -> None:
    """Roughness 0 lands, 1 is excessive, and NaN raises before the comparison."""
    plane = PlaneModel(Vec3(0.0, 0.0, 1.0), 0.0)
    thresholds = LandingThresholds()
    flat = evaluate_landing_site(plane, 20, 20, 0.0, thresholds)
    assert flat.safe_to_land is True
    rough = evaluate_landing_site(plane, 20, 20, 1.0, thresholds)
    assert rough.safe_to_land is False
    assert rough.rejection_reason == "excessive_roughness"
    with pytest.raises(ValueError, match="roughness_rms_m must be finite"):
        evaluate_landing_site(plane, 20, 20, float("nan"), thresholds)


def test_evaluate_landing_site_rejects_non_finite_inlier_count() -> None:
    """Count 20 lands, count 2 is insufficient, and NaN inlier_count raises."""
    plane = PlaneModel(Vec3(0.0, 0.0, 1.0), 0.0)
    thresholds = LandingThresholds()
    enough = evaluate_landing_site(plane, 20, 20, 0.0, thresholds)
    assert enough.safe_to_land is True
    sparse = evaluate_landing_site(plane, 2, 20, 0.0, thresholds)
    assert sparse.safe_to_land is False
    assert sparse.rejection_reason == "insufficient_inliers"
    with pytest.raises(ValueError, match="inlier_count must be finite"):
        evaluate_landing_site(plane, float("nan"), 20, 0.0, thresholds)


def test_refine_plane_reports_equal_x_offset() -> None:
    """Equal-x inliers yield exact plane offset, not float-mean drift on d."""

    def yz_span(x: float) -> list[Vec3]:
        return [Vec3(x, 0.0, 0.0), Vec3(x, 1.0, 0.0), Vec3(x, 0.0, 1.0)]

    pts12 = yz_span(0.1) * 4
    plane12 = refine_plane_inliers(pts12)
    assert plane12 is not None
    assert plane12.normal.x == 1.0
    assert plane12.normal.y == 0.0
    assert plane12.normal.z == 0.0
    assert plane12.d == -0.1

    pts37 = yz_span(3.7) * 4
    plane37 = refine_plane_inliers(pts37)
    assert plane37 is not None
    assert plane37.normal.x == 1.0
    assert plane37.d == -3.7

    plane3 = refine_plane_inliers(yz_span(0.1))
    assert plane3 is not None
    assert plane3.normal.x == 1.0
    assert plane3.d == -0.1

    plane_xy = refine_plane_inliers(
        [Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0)]
    )
    assert plane_xy is not None
    assert plane_xy.normal.z == 1.0
    assert plane_xy.d == -0.0


def test_refine_plane_reports_equal_y_offset() -> None:
    """Equal-y inliers yield exact plane offset, not float-mean drift on d."""

    def xz_span(y: float) -> list[Vec3]:
        return [Vec3(0.0, y, 0.0), Vec3(1.0, y, 0.0), Vec3(0.0, y, 1.0)]

    pts12 = xz_span(0.1) * 4
    plane12 = refine_plane_inliers(pts12)
    assert plane12 is not None
    assert plane12.normal.y == 1.0
    assert plane12.d == -0.1

    pts37 = xz_span(3.7) * 4
    plane37 = refine_plane_inliers(pts37)
    assert plane37 is not None
    assert plane37.normal.y == 1.0
    assert plane37.d == -3.7

    plane3 = refine_plane_inliers(xz_span(0.1))
    assert plane3 is not None
    assert plane3.normal.y == 1.0
    assert plane3.d == -0.1

    plane_xy = refine_plane_inliers(
        [Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0)]
    )
    assert plane_xy is not None
    assert plane_xy.normal.z == 1.0
    assert plane_xy.d == -0.0


def test_refine_plane_reports_equal_z_offset() -> None:
    """Equal-z inliers yield exact plane offset, not float-mean drift on d."""

    def xy_span(z: float) -> list[Vec3]:
        return [Vec3(0.0, 0.0, z), Vec3(1.0, 0.0, z), Vec3(0.0, 1.0, z)]

    pts12 = xy_span(0.1) * 4
    plane12 = refine_plane_inliers(pts12)
    assert plane12 is not None
    assert plane12.normal.z == 1.0
    assert plane12.d == -0.1

    pts37 = xy_span(3.7) * 4
    plane37 = refine_plane_inliers(pts37)
    assert plane37 is not None
    assert plane37.normal.z == 1.0
    assert plane37.d == -3.7

    plane3 = refine_plane_inliers(xy_span(0.1))
    assert plane3 is not None
    assert plane3.normal.z == 1.0
    assert plane3.d == -0.1

    plane_xy = refine_plane_inliers(
        [Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0)]
    )
    assert plane_xy is not None
    assert plane_xy.normal.z == 1.0
    assert plane_xy.d == -0.0
