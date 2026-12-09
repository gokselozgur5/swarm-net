"""Unit tests for Python IMU temperature compensator."""

import math
import pytest

from swarm_net.imu_temp_compensator import ImuTempConfig, ImuTempSample, compensate_imu


def _base_cfg() -> ImuTempConfig:
    return ImuTempConfig(
        ref_temp_c=25.0,
        min_temp_c=-40.0,
        max_temp_c=85.0,
        gyro_bias=((0.1, 0.01, 0.001), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
        gyro_scale=((1.0, 0.002, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
        accel_bias=((0.0, 0.0, 0.0), (0.2, -0.01, 0.0), (0.0, 0.0, 0.0)),
        accel_scale=((1.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
    )


def test_compensates_poly2_bias_and_scale() -> None:
    cfg = _base_cfg()
    sample = ImuTempSample(temp_c=35.0, gyro=(1.3, 0.5, -0.5), accel=(0.0, 1.1, 9.81))
    out = compensate_imu(cfg, sample)
    assert math.isclose(out.gyro[0], (1.3 - 0.3) * 1.02, rel_tol=0.0, abs_tol=1e-12)
    assert math.isclose(out.accel[1], 1.1 - 0.1, rel_tol=0.0, abs_tol=1e-12)


def test_guards_nan_inf_and_out_of_range() -> None:
    cfg = _base_cfg()
    with pytest.raises(ValueError):
        compensate_imu(cfg, ImuTempSample(temp_c=math.nan, gyro=(0.0, 0.0, 0.0), accel=(0.0, 0.0, 0.0)))
    with pytest.raises(ValueError):
        compensate_imu(cfg, ImuTempSample(temp_c=100.0, gyro=(0.0, 0.0, 0.0), accel=(0.0, 0.0, 0.0)))
    with pytest.raises(ValueError):
        compensate_imu(cfg, ImuTempSample(temp_c=25.0, gyro=(math.inf, 0.0, 0.0), accel=(0.0, 0.0, 0.0)))
