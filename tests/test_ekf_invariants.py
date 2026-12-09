"""Deterministic invariant and boundary tests for EKF6State."""

from __future__ import annotations

import numpy as np
import pytest

from swarm_net.ekf import EKF6State


def _assert_sym_psd(cov: np.ndarray, tol: float = 1e-10) -> None:
    """Assert matrix is finite, symmetric, and positive semi-definite."""
    assert np.all(np.isfinite(cov))
    assert np.allclose(cov, cov.T, atol=tol)
    eigvals = np.linalg.eigvalsh(0.5 * (cov + cov.T))
    assert np.all(eigvals >= -tol)


def test_covariance_symmetry_and_psd_across_predict_update() -> None:
    """Covariance stays symmetric and PSD across predict and update cycles."""
    ekf = EKF6State(process_noise=0.05)
    R_pos = np.eye(3) * 0.2
    R_vel = np.eye(3) * 0.1
    for step in range(25):
        ekf.predict(dt=0.05, accel=np.array([0.2, -0.1, 0.05]))
        _assert_sym_psd(ekf.P)
        ekf.update_position(np.array([step * 0.05, 0.0, 0.0]), R_pos)
        _assert_sym_psd(ekf.P)
        ekf.update_velocity(np.array([1.0, 0.0, 0.0]), R_vel)
        _assert_sym_psd(ekf.P)


@pytest.mark.parametrize("bad_dt", [0.0, -0.1, np.nan, np.inf, -np.inf])
def test_predict_rejects_non_positive_or_non_finite_dt(bad_dt: float) -> None:
    """Predict raises ValueError for zero, negative, NaN, or infinite dt."""
    ekf = EKF6State()
    state_before = ekf.x.copy()
    cov_before = ekf.P.copy()
    with pytest.raises(ValueError, match="dt must be positive"):
        ekf.predict(bad_dt)
    assert np.array_equal(ekf.x, state_before)
    assert np.array_equal(ekf.P, cov_before)
