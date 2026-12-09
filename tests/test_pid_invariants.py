"""Invariant and boundary tests for swarm_net.pid."""

import math

import pytest

from swarm_net.pid import AxisPID, PID3Axis, PIDGains


def test_zero_error_produces_zero_pd_output() -> None:
    """Zero error with zero integral state yields zero output."""
    pid = AxisPID(PIDGains(kp=2.5, ki=1.0, kd=0.5))
    assert pid.update(setpoint=3.0, measurement=3.0, dt=0.1) == 0.0
    assert pid.update(setpoint=3.0, measurement=3.0, dt=0.1) == 0.0


def test_integral_anti_windup_clamps_accumulator() -> None:
    """Integral accumulator is clamped to [-integral_limit, integral_limit]."""
    pid = AxisPID(PIDGains(kp=0.0, ki=2.0, kd=0.0, integral_limit=1.5))
    for _ in range(10):
        out_pos = pid.update(setpoint=5.0, measurement=0.0, dt=0.5)
    assert out_pos == pytest.approx(3.0)

    for _ in range(20):
        out_neg = pid.update(setpoint=0.0, measurement=5.0, dt=0.5)
    assert out_neg == pytest.approx(-3.0)


def test_output_saturation_bounds() -> None:
    """Controller output is clamped to [-output_limit, output_limit]."""
    pid = AxisPID(PIDGains(kp=10.0, ki=0.0, kd=0.0, output_limit=4.0))
    assert pid.update(setpoint=5.0, measurement=0.0, dt=0.1) == 4.0
    assert pid.update(setpoint=-5.0, measurement=0.0, dt=0.1) == -4.0
