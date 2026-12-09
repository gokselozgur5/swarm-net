"""Unit tests for swarm_net.mahony_ahrs_filter."""

import math
import pytest

from swarm_net.mahony_ahrs_filter import MahonyAhrsFilter, MahonyConfig


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        MahonyAhrsFilter(MahonyConfig(kp=-0.1, ki=0.0))
    with pytest.raises(ValueError):
        MahonyAhrsFilter(MahonyConfig(kp=1.0, ki=math.nan))
    flt = MahonyAhrsFilter()
    with pytest.raises(ValueError):
        flt.update((0.0, 0.0, 0.0), (0.0, 0.0, 9.81), 0.0)
    with pytest.raises(ValueError):
        flt.update((math.nan, 0.0, 0.0), (0.0, 0.0, 9.81), 0.01)


def test_converges_to_tilted_gravity_and_keeps_unit_norm() -> None:
    flt = MahonyAhrsFilter(MahonyConfig(kp=2.0, ki=0.1))
    roll_target = 0.3
    accel = (0.0, math.sin(roll_target) * 9.81, math.cos(roll_target) * 9.81)
    for _ in range(400):
        q = flt.update((0.0, 0.0, 0.0), accel, 0.01)
        norm = math.sqrt(sum(c * c for c in q))
        assert abs(norm - 1.0) < 1e-12
    roll, pitch, _ = flt.euler_rpy()
    assert abs(roll - roll_target) < 0.02
    assert abs(pitch) < 0.02


def test_compensates_constant_gyro_bias() -> None:
    flt = MahonyAhrsFilter(MahonyConfig(kp=2.0, ki=0.5))
    for _ in range(600):
        flt.update((0.05, -0.03, 0.0), (0.0, 0.0, 9.81), 0.01)
    roll, pitch, _ = flt.euler_rpy()
    assert abs(roll) < 0.02
    assert abs(pitch) < 0.02
