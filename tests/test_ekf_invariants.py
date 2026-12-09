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


def test_innovation_convergence_toward_constant_target() -> None:
    """Repeated position updates converge state toward the measured target."""
    ekf = EKF6State(
        initial_state=np.array([10.0, -5.0, 2.0, 0.0, 0.0, 0.0]),
        initial_cov=np.eye(6) * 2.0,
        process_noise=0.01,
    )
    target = np.array([1.5, 2.5, -3.5])
    R_pos = np.eye(3) * 0.05
    initial_err = np.linalg.norm(ekf.x[0:3] - target)
    for _ in range(30):
        ekf.predict(dt=0.02)
        ekf.update_position(target, R_pos)
    final_err = np.linalg.norm(ekf.x[0:3] - target)
    assert final_err < 0.05 * initial_err
    assert np.all(np.isfinite(ekf.x))


def test_multi_step_constant_velocity_stability() -> None:
    """Multi-step predict-update loop tracks constant-velocity trajectory stably."""
    vel = np.array([1.2, -0.8, 0.4])
    ekf = EKF6State(
        initial_state=np.array([0.0, 0.0, 0.0, *vel]),
        initial_cov=np.eye(6) * 0.1,
        process_noise=0.005,
    )
    dt = 0.05
    R_pos = np.eye(3) * 0.02
    for step in range(1, 51):
        ekf.predict(dt=dt)
        true_pos = vel * (step * dt)
        ekf.update_position(true_pos, R_pos)
        _assert_sym_psd(ekf.P)
    assert np.allclose(ekf.x[0:3], vel * (50 * dt), atol=1e-6)
    assert np.allclose(ekf.x[3:6], vel, atol=1e-6)
