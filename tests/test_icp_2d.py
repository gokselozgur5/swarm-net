"""Unit tests for 2D ICP scan matching."""

from __future__ import annotations

import numpy as np
import pytest

from swarm_net.icp_2d import ICPConfig, best_fit_transform, find_nearest_neighbors, icp_2d


def test_best_fit_transform_exact() -> None:
    src = np.array([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]])
    angle = np.deg2rad(30.0)
    rot_true = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    trans_true = np.array([1.5, -2.0])
    tgt = (rot_true @ src.T).T + trans_true

    rot, trans = best_fit_transform(src, tgt)
    np.testing.assert_allclose(rot, rot_true, atol=1e-6)
    np.testing.assert_allclose(trans, trans_true, atol=1e-6)


def test_icp_2d_aligns_rotated_translated_scan() -> None:
    rng = np.random.default_rng(42)
    src = rng.uniform(-5.0, 5.0, size=(30, 2))
    angle = np.deg2rad(12.0)
    rot_true = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    trans_true = np.array([0.8, -0.4])
    tgt = (rot_true @ src.T).T + trans_true

    result = icp_2d(src, tgt, ICPConfig(max_iterations=50, tolerance=1e-8))
    assert result.converged
    assert result.rmse < 1e-6
    np.testing.assert_allclose(result.rotation, rot_true, atol=1e-4)
    np.testing.assert_allclose(result.translation, trans_true, atol=1e-4)


def test_icp_2d_empty_raises() -> None:
    with pytest.raises(ValueError, match="non-empty"):
        icp_2d(np.empty((0, 2)), np.array([[0.0, 0.0]]))


def test_icp_2d_rejects_non_finite():
    valid = np.array([[0.0, 0.0], [1.0, 0.0]])
    with pytest.raises(ValueError, match="finite"):
        icp_2d(np.array([[np.nan, 0.0], [1.0, 0.0]]), valid)
    with pytest.raises(ValueError, match="finite"):
        icp_2d(valid, np.array([[0.0, np.inf], [1.0, 0.0]]))


def test_find_nearest_neighbors_keeps_first_on_equal_distance() -> None:
    source = np.array([[0.0, 0.0]])
    target = np.array([[1.0, 0.0], [-1.0, 0.0]])
    _, indices, _ = find_nearest_neighbors(source, target, max_distance=1.0)
    assert indices.tolist() == [0]
