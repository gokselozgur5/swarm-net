"""Unit tests for GyroStaticBiasCal."""

import math
import pytest

from swarm_net.gyro_static_bias_cal import (
    GyroBiasConfig,
    GyroBiasStatus,
    GyroStaticBiasCal,
)


def _cfg() -> GyroBiasConfig:
    return GyroBiasConfig(window_size=4, max_variance=1e-4, min_samples=3)


def test_rejects_invalid_config() -> None:
    for bad in [
        GyroBiasConfig(window_size=0, max_variance=1e-4, min_samples=3),
        GyroBiasConfig(window_size=4, max_variance=1e-4, min_samples=0),
        GyroBiasConfig(window_size=4, max_variance=0.0, min_samples=3),
        GyroBiasConfig(window_size=4, max_variance=math.nan, min_samples=3),
    ]:
        with pytest.raises(ValueError):
            GyroStaticBiasCal(bad)


def test_rejects_non_finite_sample() -> None:
    cal = GyroStaticBiasCal(_cfg())
    with pytest.raises(ValueError):
        cal.update((math.nan, 0.0, 0.0))
    with pytest.raises(ValueError):
        cal.update((0.0, math.inf, 0.0))


def test_converges_on_stationary_samples() -> None:
    cal = GyroStaticBiasCal(_cfg())
    assert cal.update((0.01, -0.02, 0.03)) == GyroBiasStatus.COLLECTING
    assert cal.update((0.01, -0.02, 0.03)) == GyroBiasStatus.COLLECTING
    assert cal.update((0.01, -0.02, 0.03)) == GyroBiasStatus.CONVERGED
    b = cal.bias()
    assert b is not None and math.isclose(b[0], 0.01) and math.isclose(b[1], -0.02) and math.isclose(b[2], 0.03)


def test_resets_on_motion_spike() -> None:
    cal = GyroStaticBiasCal(_cfg())
    cal.update((0.01, 0.01, 0.01))
    cal.update((0.01, 0.01, 0.01))
    assert cal.update((0.5, 0.01, 0.01)) == GyroBiasStatus.MOTION_DETECTED
    assert cal.bias() is None


def test_equal_x_reports_that_bias() -> None:
    cfg = GyroBiasConfig(window_size=10, max_variance=1e-6, min_samples=10)
    cal = GyroStaticBiasCal(cfg)
    for _ in range(10):
        cal.update((0.1, 0.0, 0.0))
    b = cal.bias()
    assert b is not None
    assert b[0] == 0.1 and b[1] == 0.0 and b[2] == 0.0

    cal = GyroStaticBiasCal(cfg)
    for _ in range(10):
        cal.update((3.7, 0.0, 0.0))
    b = cal.bias()
    assert b is not None and b[0] == 3.7

    cal = GyroStaticBiasCal(GyroBiasConfig(window_size=1, max_variance=1e-6, min_samples=1))
    cal.update((0.1, 0.0, 0.0))
    b = cal.bias()
    assert b is not None and b[0] == 0.1

    cal = GyroStaticBiasCal(GyroBiasConfig(window_size=2, max_variance=1.0, min_samples=2))
    cal.update((0.1, 0.0, 0.0))
    cal.update((0.2, 0.0, 0.0))
    b = cal.bias()
    assert b is not None and b[0] == 0.15000000000000002


def test_equal_y_reports_that_bias() -> None:
    cfg = GyroBiasConfig(window_size=10, max_variance=1e-6, min_samples=10)
    cal = GyroStaticBiasCal(cfg)
    for _ in range(10):
        cal.update((0.0, 0.1, 0.0))
    b = cal.bias()
    assert b is not None
    assert b[0] == 0.0 and b[1] == 0.1 and b[2] == 0.0

    cal = GyroStaticBiasCal(cfg)
    for _ in range(10):
        cal.update((0.0, 3.7, 0.0))
    b = cal.bias()
    assert b is not None and b[1] == 3.7

    cal = GyroStaticBiasCal(GyroBiasConfig(window_size=1, max_variance=1e-6, min_samples=1))
    cal.update((0.0, 0.1, 0.0))
    b = cal.bias()
    assert b is not None and b[1] == 0.1

    cal = GyroStaticBiasCal(GyroBiasConfig(window_size=2, max_variance=1.0, min_samples=2))
    cal.update((0.0, 0.1, 0.0))
    cal.update((0.0, 0.2, 0.0))
    b = cal.bias()
    assert b is not None and b[1] == 0.15000000000000002


def test_equal_z_reports_that_bias() -> None:
    cfg = GyroBiasConfig(window_size=10, max_variance=1e-6, min_samples=10)
    cal = GyroStaticBiasCal(cfg)
    for _ in range(10):
        cal.update((0.0, 0.0, 0.1))
    b = cal.bias()
    assert b is not None
    assert b[0] == 0.0 and b[1] == 0.0 and b[2] == 0.1

    cal = GyroStaticBiasCal(cfg)
    for _ in range(10):
        cal.update((0.0, 0.0, 3.7))
    b = cal.bias()
    assert b is not None and b[2] == 3.7

    cal = GyroStaticBiasCal(GyroBiasConfig(window_size=1, max_variance=1e-6, min_samples=1))
    cal.update((0.0, 0.0, 0.1))
    b = cal.bias()
    assert b is not None and b[2] == 0.1

    cal = GyroStaticBiasCal(GyroBiasConfig(window_size=2, max_variance=1.0, min_samples=2))
    cal.update((0.0, 0.0, 0.1))
    cal.update((0.0, 0.0, 0.2))
    b = cal.bias()
    assert b is not None and b[2] == 0.15000000000000002
