"""Unit tests for the adaptive 1G-gated complementary attitude filter."""

import math
import pytest

from swarm_net.complementary_attitude import (
    AttitudeState,
    ComplementaryAttitudeConfig,
    ComplementaryAttitudeFilter,
)


def test_config_validation_rejects_invalid_bounds() -> None:
    with pytest.raises(ValueError):
        ComplementaryAttitudeFilter(ComplementaryAttitudeConfig(alpha=1.2))
    with pytest.raises(ValueError):
        ComplementaryAttitudeFilter(ComplementaryAttitudeConfig(alpha=math.nan))
    with pytest.raises(ValueError):
        ComplementaryAttitudeFilter(ComplementaryAttitudeConfig(gravity=0.0))
    with pytest.raises(ValueError):
        ComplementaryAttitudeFilter(ComplementaryAttitudeConfig(accel_gate_g=-0.1))


def test_update_rejects_bad_dt_and_non_finite_inputs() -> None:
    f = ComplementaryAttitudeFilter()
    with pytest.raises(ValueError):
        f.update(0.0, 0.0, 0.0, 0.0, 9.80665, 0.0)
    with pytest.raises(ValueError):
        f.update(math.nan, 0.0, 0.0, 0.0, 9.80665, 0.01)


def test_accel_trust_rejects_non_finite_axis() -> None:
    f = ComplementaryAttitudeFilter()
    assert math.isclose(f.accel_trust(0.0, 0.0, 9.80665), 1.0, abs_tol=1e-9)
    assert math.isclose(f.accel_trust(0.0, 0.0, 0.0), 0.0, abs_tol=1e-9)
    with pytest.raises(ValueError, match="accelerometer axes must be finite"):
        f.accel_trust(float("nan"), 0.0, 0.0)


def test_gates_out_accel_when_deviating_from_1g_and_resets() -> None:
    f = ComplementaryAttitudeFilter()
    s0 = f.update(0.0, 0.0, 0.0, 0.0, 9.80665, 0.01)
    assert abs(s0.roll) < 1e-9 and abs(s0.pitch) < 1e-9
    assert math.isclose(f.accel_trust(0.0, 0.0, 9.80665), 1.0, abs_tol=1e-9)
    assert math.isclose(f.accel_trust(0.0, 0.0, 20.0), 0.0, abs_tol=1e-9)
    s1 = f.update(1.0, 0.0, 0.0, 20.0, 20.0, 0.1)
    assert math.isclose(s1.roll, 0.1, abs_tol=1e-9)
    f.reset()
    assert f.state == AttitudeState()
