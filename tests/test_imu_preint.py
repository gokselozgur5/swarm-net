"""Unit tests for IMU pre-integration."""

import math
import pytest

from swarm_net.imu_preint import ImuPreintegrator, ImuSample


def test_zero_motion() -> None:
    pre = ImuPreintegrator()
    for _ in range(10):
        pre.integrate(ImuSample(accel=(0.0, 0.0, 0.0), gyro=(0.0, 0.0, 0.0), dt=0.01))
    assert pre.total_dt == pytest.approx(0.1)
    assert pre.delta_p == pytest.approx((0.0, 0.0, 0.0))
    assert pre.delta_v == pytest.approx((0.0, 0.0, 0.0))
    assert pre.delta_q == pytest.approx((1.0, 0.0, 0.0, 0.0))


def test_constant_acceleration() -> None:
    pre = ImuPreintegrator()
    for _ in range(100):
        pre.integrate(ImuSample(accel=(2.0, 0.0, 0.0), gyro=(0.0, 0.0, 0.0), dt=0.01))
    assert pre.total_dt == pytest.approx(1.0)
    assert pre.delta_v[0] == pytest.approx(2.0, abs=1e-6)
    assert pre.delta_p[0] == pytest.approx(1.0, abs=1e-2)


def test_constant_yaw_rotation() -> None:
    pre = ImuPreintegrator()
    rate = math.pi / 2.0
    for _ in range(100):
        pre.integrate(ImuSample(accel=(0.0, 0.0, 0.0), gyro=(0.0, 0.0, rate), dt=0.01))
    expected_w = math.cos(math.pi / 4.0)
    expected_z = math.sin(math.pi / 4.0)
    assert pre.delta_q[0] == pytest.approx(expected_w, abs=1e-4)
    assert pre.delta_q[3] == pytest.approx(expected_z, abs=1e-4)


def test_bias_compensation_and_reset() -> None:
    pre = ImuPreintegrator(accel_bias=(0.1, 0.0, 0.0), gyro_bias=(0.0, 0.0, 0.05))
    pre.integrate(ImuSample(accel=(0.1, 0.0, 0.0), gyro=(0.0, 0.0, 0.05), dt=0.1))
    assert pre.delta_p == pytest.approx((0.0, 0.0, 0.0))
    assert pre.delta_v == pytest.approx((0.0, 0.0, 0.0))
    assert pre.delta_q == pytest.approx((1.0, 0.0, 0.0, 0.0))
    pre.reset()
    assert pre.total_dt == 0.0


@pytest.mark.parametrize(
    "bad_sample",
    [
        ImuSample(accel=(math.nan, 0.0, 0.0), gyro=(0.0, 0.0, 0.0), dt=0.01),
        ImuSample(accel=(0.0, math.inf, 0.0), gyro=(0.0, 0.0, 0.0), dt=0.01),
        ImuSample(accel=(0.0, 0.0, 0.0), gyro=(0.0, 0.0, math.nan), dt=0.01),
        ImuSample(accel=(0.0, 0.0, 0.0), gyro=(-math.inf, 0.0, 0.0), dt=0.01),
        ImuSample(accel=(0.0, 0.0, 0.0), gyro=(0.0, 0.0, 0.0), dt=math.nan),
        ImuSample(accel=(0.0, 0.0, 0.0), gyro=(0.0, 0.0, 0.0), dt=math.inf),
    ],
)
def test_non_finite_sample_rejected_without_mutating_state(
    bad_sample: ImuSample,
) -> None:
    pre = ImuPreintegrator()
    valid = ImuSample(accel=(2.0, 0.0, 0.0), gyro=(0.0, 0.0, 0.0), dt=0.01)
    pre.integrate(valid)
    snapshot = (pre.delta_p, pre.delta_v, pre.delta_q, pre.total_dt)

    with pytest.raises(ValueError):
        pre.integrate(bad_sample)

    assert (pre.delta_p, pre.delta_v, pre.delta_q, pre.total_dt) == snapshot

    pre.integrate(valid)
    assert all(math.isfinite(v) for v in (*pre.delta_p, *pre.delta_v, *pre.delta_q))
    assert math.isfinite(pre.total_dt)
    assert pre.total_dt == pytest.approx(0.02)
