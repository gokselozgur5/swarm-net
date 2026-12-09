"""Unit tests for 1D constant-velocity Kalman filter."""

import math
import pytest
from swarm_net.scalar_kalman_filter import ScalarKalmanFilter1D


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="pos"):
        ScalarKalmanFilter1D(math.nan, 0.0, 1.0, 1.0, 0.1, 0.5)
    with pytest.raises(ValueError, match="pos_var"):
        ScalarKalmanFilter1D(0.0, 0.0, 0.0, 1.0, 0.1, 0.5)
    kf = ScalarKalmanFilter1D(0.0, 0.0, 1.0, 1.0, 0.1, 0.5)
    with pytest.raises(ValueError, match="dt"):
        kf.predict(0.0)
    with pytest.raises(ValueError, match="measurement"):
        kf.update(math.inf)


def test_tracks_constant_velocity_and_gates_outliers() -> None:
    kf = ScalarKalmanFilter1D(0.0, 2.0, 1.0, 1.0, 0.1, 0.5, mahalanobis_gate_sq=9.0)
    for step in range(1, 6):
        kf.predict(0.1)
        assert kf.update(0.2 * step) is True
    assert abs(kf.pos - 1.0) < 0.2
    snap_pos, snap_vel, snap_cov = kf.pos, kf.vel, [row[:] for row in kf.cov]
    assert kf.update(50.0) is False
    assert (kf.pos, kf.vel, kf.cov) == (snap_pos, snap_vel, snap_cov)
    assert abs(kf.cov[0][1] - kf.cov[1][0]) < 1e-12
    assert kf.cov[0][0] > 0.0 and kf.cov[1][1] > 0.0
