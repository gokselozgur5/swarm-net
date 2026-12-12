"""Unit tests for GPS-denied optical flow velocity and drift estimator."""

import pytest

from swarm_net.optical_flow import (
    OpticalFlowEstimator,
    OpticalFlowSample,
    compensate_gyro,
    estimate_velocity,
)


def test_compensate_gyro_removes_rotation() -> None:
    fx, fy = compensate_gyro(1.5, -0.5, 0.5, 1.0)
    assert fx == pytest.approx(0.5)
    assert fy == pytest.approx(0.0)


def test_estimate_velocity_scales_by_altitude() -> None:
    sample = OpticalFlowSample(flow_x_rad_s=2.0, flow_y_rad_s=-1.0, altitude_m=3.0)
    vx, vy = estimate_velocity(sample)
    assert vx == pytest.approx(6.0)
    assert vy == pytest.approx(-3.0)


def test_estimate_velocity_rejects_nan_flow_x() -> None:
    finite = OpticalFlowSample(1.0, 0.0, altitude_m=10.0)
    assert estimate_velocity(finite) == (10.0, 0.0)
    with pytest.raises(ValueError):
        estimate_velocity(OpticalFlowSample(float("nan"), 0.0, altitude_m=10.0))


def test_estimate_velocity_rejects_positive_infinite_flow_x() -> None:
    assert estimate_velocity(OpticalFlowSample(1.0, 0.0, altitude_m=10.0)) == (10.0, 0.0)
    assert estimate_velocity(OpticalFlowSample(1.0, 0.0, altitude_m=0.0)) == (0.0, 0.0)
    with pytest.raises(ValueError, match="flow_x_rad_s must be finite"):
        estimate_velocity(OpticalFlowSample(float("inf"), 0.0, altitude_m=10.0))


def test_estimate_velocity_rejects_negative_infinite_flow_x() -> None:
    assert estimate_velocity(OpticalFlowSample(1.0, 0.0, altitude_m=10.0)) == (10.0, 0.0)
    with pytest.raises(ValueError, match="flow_x_rad_s must be finite"):
        estimate_velocity(OpticalFlowSample(float("-inf"), 0.0, altitude_m=10.0))


def test_estimate_velocity_rejects_nan_flow_y() -> None:
    finite = OpticalFlowSample(0.0, 1.0, altitude_m=10.0)
    assert estimate_velocity(finite) == (0.0, 10.0)
    with pytest.raises(ValueError):
        estimate_velocity(OpticalFlowSample(0.0, float("nan"), altitude_m=10.0))


def test_estimate_velocity_rejects_positive_infinite_flow_y() -> None:
    assert estimate_velocity(OpticalFlowSample(0.0, 1.0, altitude_m=10.0)) == (0.0, 10.0)
    with pytest.raises(ValueError, match="flow_y_rad_s must be finite"):
        estimate_velocity(OpticalFlowSample(0.0, float("inf"), altitude_m=10.0))


def test_estimate_velocity_rejects_negative_infinite_flow_y() -> None:
    assert estimate_velocity(OpticalFlowSample(0.0, 1.0, altitude_m=10.0)) == (0.0, 10.0)
    with pytest.raises(ValueError, match="flow_y_rad_s must be finite"):
        estimate_velocity(OpticalFlowSample(0.0, float("-inf"), altitude_m=10.0))


def test_estimate_velocity_rejects_nan_gyro_y() -> None:
    finite = OpticalFlowSample(1.0, 0.0, 0.0, 0.2, altitude_m=10.0)
    assert estimate_velocity(finite) == (8.0, 0.0)
    with pytest.raises(ValueError):
        estimate_velocity(OpticalFlowSample(1.0, 0.0, 0.0, float("nan"), altitude_m=10.0))


def test_estimate_velocity_rejects_positive_infinite_gyro_y() -> None:
    assert estimate_velocity(OpticalFlowSample(1.0, 0.0, 0.0, 0.2, altitude_m=10.0)) == (8.0, 0.0)
    with pytest.raises(ValueError, match="gyro_y_rad_s must be finite"):
        estimate_velocity(OpticalFlowSample(1.0, 0.0, 0.0, float("inf"), altitude_m=10.0))


def test_estimate_velocity_rejects_negative_infinite_gyro_y() -> None:
    assert estimate_velocity(OpticalFlowSample(1.0, 0.0, 0.0, 0.2, altitude_m=10.0)) == (8.0, 0.0)
    with pytest.raises(ValueError, match="gyro_y_rad_s must be finite"):
        estimate_velocity(OpticalFlowSample(1.0, 0.0, 0.0, float("-inf"), altitude_m=10.0))


def test_estimate_velocity_rejects_nan_gyro_x() -> None:
    finite = OpticalFlowSample(0.0, 1.0, 0.2, 0.0, altitude_m=10.0)
    assert estimate_velocity(finite) == (0.0, 12.0)
    with pytest.raises(ValueError):
        estimate_velocity(OpticalFlowSample(0.0, 1.0, float("nan"), 0.0, altitude_m=10.0))


def test_estimate_velocity_rejects_positive_infinite_gyro_x() -> None:
    assert estimate_velocity(OpticalFlowSample(0.0, 1.0, 0.2, 0.0, altitude_m=10.0)) == (0.0, 12.0)
    with pytest.raises(ValueError, match="gyro_x_rad_s must be finite"):
        estimate_velocity(OpticalFlowSample(0.0, 1.0, float("inf"), 0.0, altitude_m=10.0))


def test_estimate_velocity_rejects_negative_infinite_gyro_x() -> None:
    assert estimate_velocity(OpticalFlowSample(0.0, 1.0, 0.2, 0.0, altitude_m=10.0)) == (0.0, 12.0)
    with pytest.raises(ValueError, match="gyro_x_rad_s must be finite"):
        estimate_velocity(OpticalFlowSample(0.0, 1.0, float("-inf"), 0.0, altitude_m=10.0))


def test_estimate_velocity_rejects_non_finite_altitude() -> None:
    finite = OpticalFlowSample(flow_x_rad_s=1.0, flow_y_rad_s=0.0, altitude_m=2.0)
    vx, vy = estimate_velocity(finite)
    assert (vx, vy) == (2.0, 0.0)
    with pytest.raises(ValueError):
        estimate_velocity(
            OpticalFlowSample(flow_x_rad_s=1.0, flow_y_rad_s=0.0, altitude_m=float("nan"))
        )


def test_estimate_velocity_rejects_negative_altitude() -> None:
    assert estimate_velocity(OpticalFlowSample(1.0, 0.0, altitude_m=10.0)) == (10.0, 0.0)
    assert estimate_velocity(OpticalFlowSample(1.0, 0.0, altitude_m=0.0)) == (0.0, 0.0)
    with pytest.raises(ValueError, match="altitude_m must be non-negative"):
        estimate_velocity(OpticalFlowSample(1.0, 0.0, altitude_m=-10.0))


def test_estimator_integrates_and_tracks_drift() -> None:
    est = OpticalFlowEstimator(min_quality=0.5, drift_rate_m_s=0.1)
    out = est.update(OpticalFlowSample(flow_x_rad_s=1.0, flow_y_rad_s=0.0, altitude_m=2.0, dt_s=0.5))
    assert out.valid is True
    assert out.vx_m_s == pytest.approx(2.0)
    assert out.pos_x_m == pytest.approx(1.0)
    assert out.drift_radius_m > 0.0


def test_estimator_rejects_low_quality_and_resets() -> None:
    est = OpticalFlowEstimator(min_quality=0.6)
    out = est.update(OpticalFlowSample(flow_x_rad_s=2.0, flow_y_rad_s=0.0, quality=0.3, dt_s=0.5))
    assert out.valid is False
    assert out.pos_x_m == 0.0
    est.reset()
    assert est.drift_radius_m == 0.0


def test_estimator_rejects_non_finite_min_quality() -> None:
    sample = OpticalFlowSample(1.0, 0.0, altitude_m=2.0, quality=0.1, dt_s=1.0)
    low = OpticalFlowEstimator(min_quality=0.5).update(sample)
    assert low.valid is False
    assert low.pos_x_m == 0.0
    with pytest.raises(ValueError):
        OpticalFlowEstimator(min_quality=float("nan")).update(sample)


def test_estimator_rejects_negative_min_quality() -> None:
    sample = OpticalFlowSample(1.0, 0.0, altitude_m=10.0, quality=0.1, dt_s=0.02)
    low = OpticalFlowEstimator(min_quality=0.5).update(sample)
    assert low.valid is False
    with pytest.raises(ValueError, match="min_quality must be non-negative"):
        OpticalFlowEstimator(min_quality=-1.0).update(sample)


def test_estimator_rejects_non_finite_drift_rate() -> None:
    sample = OpticalFlowSample(1.0, 0.0, altitude_m=2.0, quality=1.0, dt_s=1.0)
    finite = OpticalFlowEstimator(drift_rate_m_s=0.02).update(sample)
    assert finite.drift_radius_m == 0.04
    with pytest.raises(ValueError):
        OpticalFlowEstimator(drift_rate_m_s=float("nan")).update(sample)


def test_estimator_rejects_negative_drift_rate() -> None:
    sample = OpticalFlowSample(1.0, 0.0, altitude_m=10.0, quality=1.0, dt_s=0.02)
    finite = OpticalFlowEstimator(drift_rate_m_s=0.02).update(sample)
    assert finite.drift_radius_m == 0.0024000000000000002
    with pytest.raises(ValueError, match="drift_rate_m_s must be non-negative"):
        OpticalFlowEstimator(drift_rate_m_s=-1.0).update(sample)


def test_estimator_rejects_non_finite_inputs() -> None:
    est = OpticalFlowEstimator()
    out_nan = est.update(OpticalFlowSample(flow_x_rad_s=float("nan"), flow_y_rad_s=0.0))
    assert out_nan.valid is False
    assert est.pos_x_m == 0.0
    assert est.drift_radius_m == 0.0
    out_inf = est.update(OpticalFlowSample(flow_x_rad_s=1.0, flow_y_rad_s=0.0, dt_s=float("inf")))
    assert out_inf.valid is False
    assert est.pos_x_m == 0.0
