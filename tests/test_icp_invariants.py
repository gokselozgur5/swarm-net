"""Deterministic invariant and boundary tests for 2D ICP scan matching."""

from __future__ import annotations

import numpy as np
import pytest

from swarm_net.icp_2d import ICPConfig, icp_2d


def _sample_cloud() -> np.ndarray:
    """Return a non-symmetric 2D point cloud for rigid transform recovery."""
    return np.array(
        [
            [0.0, 0.0],
            [2.0, 0.0],
            [2.0, 1.0],
            [0.5, 1.8],
            [-1.0, 1.2],
        ],
        dtype=float,
    )


def test_identity_transform_zero_residual() -> None:
    """Aligning identical clouds yields identity transform and zero RMSE."""
    pts = _sample_cloud()
    res = icp_2d(pts, pts)
    assert res.converged is True
    assert res.rmse == pytest.approx(0.0, abs=1e-12)
    np.testing.assert_allclose(res.rotation, np.eye(2), atol=1e-9)
    np.testing.assert_allclose(res.translation, np.zeros(2), atol=1e-9)


def test_pure_translation_recovery() -> None:
    """ICP recovers a pure 2D translation within tolerance."""
    src = _sample_cloud()
    shift = np.array([0.4, -0.3])
    tgt = src + shift
    res = icp_2d(src, tgt, ICPConfig(max_iterations=50, tolerance=1e-9))
    assert res.converged is True
    assert res.rmse == pytest.approx(0.0, abs=1e-6)
    np.testing.assert_allclose(res.rotation, np.eye(2), atol=1e-6)
    np.testing.assert_allclose(res.translation, shift, atol=1e-6)


def test_pure_rotation_recovery_and_orthogonality() -> None:
    """ICP recovers a small pure 2D rotation and preserves SO(2) invariants."""
    src = _sample_cloud()
    theta = np.deg2rad(12.0)
    rot_true = np.array(
        [[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]],
        dtype=float,
    )
    tgt = (rot_true @ src.T).T
    res = icp_2d(src, tgt, ICPConfig(max_iterations=80, tolerance=1e-9))
    assert res.converged is True
    assert res.rmse == pytest.approx(0.0, abs=1e-6)
    np.testing.assert_allclose(res.rotation, rot_true, atol=1e-6)
    np.testing.assert_allclose(res.translation, np.zeros(2), atol=1e-6)
    np.testing.assert_allclose(res.rotation.T @ res.rotation, np.eye(2), atol=1e-9)
    assert np.linalg.det(res.rotation) == pytest.approx(1.0, abs=1e-9)


def test_empty_point_cloud_raises_value_error() -> None:
    """Empty source or target point cloud raises ValueError."""
    pts = _sample_cloud()
    empty = np.empty((0, 2), dtype=float)
    with pytest.raises(ValueError, match="non-empty"):
        icp_2d(empty, pts)
    with pytest.raises(ValueError, match="non-empty"):
        icp_2d(pts, empty)


@pytest.mark.parametrize("bad_val", [np.nan, np.inf, -np.inf])
def test_non_finite_point_cloud_raises_value_error(bad_val: float) -> None:
    """NaN or infinite coordinates in source or target raise ValueError."""
    pts = _sample_cloud()
    bad = pts.copy()
    bad[0, 0] = bad_val
    with pytest.raises(ValueError, match="finite"):
        icp_2d(bad, pts)
    with pytest.raises(ValueError, match="finite"):
        icp_2d(pts, bad)


def test_degenerate_collinear_cloud_stays_finite() -> None:
    """Degenerate collinear clouds terminate cleanly with finite SO(2) output."""
    line = np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]], dtype=float)
    res = icp_2d(line, line + np.array([0.2, 0.0]))
    assert np.all(np.isfinite(res.rotation))
    assert np.all(np.isfinite(res.translation))
    assert np.isfinite(res.rmse)
    assert np.linalg.det(res.rotation) == pytest.approx(1.0, abs=1e-9)
