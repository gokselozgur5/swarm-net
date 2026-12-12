"""Unit tests for 3-axis PID controller with anti-windup."""

import pytest

from swarm_net.pid import AxisPID, PID3Axis, PIDGains


def test_proportional_and_derivative_response() -> None:
    pid = AxisPID(PIDGains(kp=2.0, ki=0.0, kd=0.5))
    assert pid.update(10.0, 6.0, 0.1) == pytest.approx(8.0)
    # error changes from 4.0 to 2.0 over 0.1s -> derivative = -20.0
    assert pid.update(10.0, 8.0, 0.1) == pytest.approx(2.0 * 2.0 + 0.5 * (-20.0))


def test_anti_windup_clamps_integral() -> None:
    pid = AxisPID(PIDGains(kp=0.0, ki=1.0, kd=0.0, integral_limit=2.5))
    for _ in range(10):
        out = pid.update(10.0, 0.0, 1.0)
    assert out == pytest.approx(2.5)


def test_output_limit_and_reset() -> None:
    pid = AxisPID(PIDGains(kp=5.0, ki=1.0, kd=0.0, output_limit=3.0))
    assert pid.update(10.0, 0.0, 1.0) == pytest.approx(3.0)
    pid.reset()
    assert pid.update(0.2, 0.0, 1.0) == pytest.approx(1.2)


def test_invalid_dt_raises() -> None:
    pid = AxisPID(PIDGains())
    with pytest.raises(ValueError):
        pid.update(1.0, 0.0, 0.0)


def test_3axis_independence() -> None:
    ctrl = PID3Axis(
        x_gains=PIDGains(kp=1.0),
        y_gains=PIDGains(kp=2.0),
        z_gains=PIDGains(kp=3.0),
    )
    out = ctrl.update((1.0, 2.0, 3.0), (0.0, 1.0, 1.0), 0.1)
    assert out == pytest.approx((1.0, 2.0, 6.0))
    ctrl.reset()
    assert ctrl.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.1) == pytest.approx((0.0, 0.0, 0.0))


@pytest.mark.parametrize("bad_limit", [-5.0, float("nan"), float("inf"), float("-inf")])
def test_invalid_output_limit_raises(bad_limit: float) -> None:
    with pytest.raises(ValueError):
        PIDGains(kp=1.0, output_limit=bad_limit)


@pytest.mark.parametrize("bad_limit", [-10.0, float("nan"), float("inf"), float("-inf")])
def test_invalid_integral_limit_raises(bad_limit: float) -> None:
    with pytest.raises(ValueError):
        PIDGains(kp=0.0, ki=1.0, integral_limit=bad_limit)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_sample_raises_and_preserves_state(bad: float) -> None:
    gains = PIDGains(kp=1.0, ki=0.5, kd=0.1, integral_limit=10.0, output_limit=10.0)
    pid = AxisPID(gains)
    clean = AxisPID(gains)
    assert pid.update(0.0, 1.0, 0.1) == pytest.approx(clean.update(0.0, 1.0, 0.1))
    saved_integral = pid._integral
    for args in [(0.0, 1.0, bad), (bad, 1.0, 0.1), (0.0, bad, 0.1)]:
        with pytest.raises(ValueError):
            pid.update(*args)
        assert pid._integral == pytest.approx(saved_integral)
    assert pid.update(0.0, 1.0, 0.1) == pytest.approx(clean.update(0.0, 1.0, 0.1))


def test_non_finite_kp_raises_and_default_step_stays_one() -> None:
    with pytest.raises(ValueError):
        PIDGains(kp=float("nan"))
    assert AxisPID(PIDGains()).update(1.0, 0.0, 1.0) == pytest.approx(1.0)


def test_non_finite_ki_raises_and_default_step_stays_one() -> None:
    with pytest.raises(ValueError):
        PIDGains(ki=float("nan"))
    assert AxisPID(PIDGains()).update(1.0, 0.0, 1.0) == pytest.approx(1.0)


def test_non_finite_kd_raises_and_default_step_stays_one() -> None:
    with pytest.raises(ValueError):
        PIDGains(kd=float("nan"))
    assert AxisPID(PIDGains()).update(1.0, 0.0, 1.0) == pytest.approx(1.0)
