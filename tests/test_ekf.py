"""Unit tests for 6-state 3D pos+vel EKF sensor fusion."""

import numpy as np
import pytest

from swarm_net.ekf import EKF6State


def test_predict_constant_velocity_and_accel() -> None:
    ekf = EKF6State(initial_state=np.array([0.0, 0.0, 0.0, 1.0, 2.0, -1.0]))
    state = ekf.predict(dt=1.0)
    assert np.allclose(state[:3], [1.0, 2.0, -1.0])
    state2 = ekf.predict(dt=1.0, accel=np.array([2.0, 0.0, 0.0]))
    assert np.allclose(state2[:3], [3.0, 4.0, -2.0])
    assert np.allclose(state2[3:6], [3.0, 2.0, -1.0])


def test_predict_rejects_non_positive_dt() -> None:
    ekf = EKF6State()
    with pytest.raises(ValueError, match="dt must be positive"):
        ekf.predict(0.0)


def test_position_and_velocity_updates_converge() -> None:
    ekf = EKF6State()
    r_pos = np.eye(3) * 0.05
    r_vel = np.eye(3) * 0.05
    init_trace = np.trace(ekf.P)
    for _ in range(15):
        ekf.predict(0.1)
        ekf.update_position(np.array([5.0, -2.0, 1.5]), r_pos)
        ekf.update_velocity(np.array([0.0, 0.0, 0.0]), r_vel)
    assert np.allclose(ekf.x[:3], [5.0, -2.0, 1.5], atol=0.1)
    assert np.allclose(ekf.x[3:6], [0.0, 0.0, 0.0], atol=0.1)
    assert np.trace(ekf.P) < init_trace


@pytest.mark.parametrize("bad_dt", [float("nan"), float("inf"), float("-inf")])
def test_predict_rejects_non_finite_dt(bad_dt: float) -> None:
    ekf = EKF6State()
    with pytest.raises(ValueError, match="dt must be"):
        ekf.predict(bad_dt)


def test_non_finite_process_noise_raises_and_default_predicts() -> None:
    ekf = EKF6State()
    ekf.predict(1.0)
    assert ekf.x[0] == 0.0
    assert ekf.P[0, 0] == 2.1
    with pytest.raises(ValueError):
        EKF6State(process_noise=float("nan"))


def test_non_finite_initial_state_raises_and_default_predicts() -> None:
    ekf = EKF6State()
    ekf.predict(1.0)
    assert ekf.x[0] == 0.0
    assert ekf.P[0, 0] == 2.1
    with pytest.raises(ValueError):
        EKF6State(initial_state=np.array([float("nan"), 0, 0, 0, 0, 0]))


def test_non_finite_initial_cov_raises_and_default_predicts() -> None:
    ekf = EKF6State()
    ekf.predict(1.0)
    assert ekf.x[0] == 0.0
    assert ekf.P[0, 0] == 2.1
    initial_cov = np.eye(6)
    initial_cov[0, 0] = float("nan")
    with pytest.raises(ValueError):
        EKF6State(initial_cov=initial_cov)


def test_non_finite_accel_raises_and_finite_accel_integrates() -> None:
    ekf = EKF6State()
    state = ekf.predict(1.0, accel=np.array([1.0, 0.0, 0.0]))
    assert state[0] == 0.5
    assert state[3] == 1.0
    with pytest.raises(ValueError):
        EKF6State().predict(1.0, accel=np.array([float("nan"), 0.0, 0.0]))


def test_non_finite_position_raises_and_finite_position_updates() -> None:
    ekf = EKF6State()
    r_pos = np.eye(3)
    state = ekf.update_position(np.array([1.0, 0.0, 0.0]), r_pos)
    assert state[0] == 0.5
    with pytest.raises(ValueError):
        EKF6State().update_position(np.array([float("nan"), 0.0, 0.0]), r_pos)


def test_non_finite_position_covariance_raises_and_eye_updates() -> None:
    ekf = EKF6State()
    state = ekf.update_position(np.array([1.0, 0.0, 0.0]), np.eye(3))
    assert state[0] == 0.5
    r_pos = np.eye(3)
    r_pos[0, 0] = float("nan")
    with pytest.raises(ValueError):
        EKF6State().update_position(np.array([1.0, 0.0, 0.0]), r_pos)


def test_non_finite_velocity_raises_and_finite_velocity_updates() -> None:
    ekf = EKF6State()
    r_vel = np.eye(3)
    state = ekf.update_velocity(np.array([1.0, 0.0, 0.0]), r_vel)
    assert state[3] == 0.5
    with pytest.raises(ValueError):
        EKF6State().update_velocity(np.array([float("nan"), 0.0, 0.0]), r_vel)


def test_non_finite_velocity_covariance_raises_and_eye_updates() -> None:
    ekf = EKF6State()
    state = ekf.update_velocity(np.array([1.0, 0.0, 0.0]), np.eye(3))
    assert state[3] == 0.5
    r_vel = np.eye(3)
    r_vel[0, 0] = float("nan")
    with pytest.raises(ValueError):
        EKF6State().update_velocity(np.array([1.0, 0.0, 0.0]), r_vel)
