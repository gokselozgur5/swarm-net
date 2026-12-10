"""Unit tests for swarm_net.backcalc_pid_awu."""

import math
import pytest
from swarm_net.backcalc_pid_awu import BackcalcPidAwu, PidConfig


def _cfg() -> PidConfig:
    return PidConfig(kp=1.0, ki=2.0, kd=0.5, kaw=1.5, out_min=-10.0, out_max=10.0)


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        BackcalcPidAwu(PidConfig(kp=1.0, ki=1.0, kd=0.0, kaw=1.0, out_min=5.0, out_max=5.0))
    pid = BackcalcPidAwu(_cfg())
    with pytest.raises(ValueError):
        pid.update(1.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        pid.update(math.nan, 0.0, 0.1)


def test_derivative_on_measurement_avoids_setpoint_kick() -> None:
    pid = BackcalcPidAwu(PidConfig(kp=0.0, ki=0.0, kd=2.0, kaw=1.0, out_min=-10.0, out_max=10.0))
    assert pid.update(0.0, 1.0, 0.1) == 0.0
    assert pid.update(10.0, 1.0, 0.1) == 0.0


def test_backcalc_prevents_windup_and_reset_clears() -> None:
    pid = BackcalcPidAwu(_cfg())
    for _ in range(50):
        assert pid.update(100.0, 0.0, 0.1) == 10.0
    assert pid.integral < 50.0
    pid.reset()
    assert pid.integral == 0.0
    assert pid.prev_meas is None
