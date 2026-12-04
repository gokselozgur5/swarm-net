"""Unit tests for subsystem watchdog and failsafe matrix."""

import pytest

from swarm_net.health_monitor import (
    FailsafeAction,
    HealthMonitor,
    HealthState,
    SubsystemConfig,
)


def test_nominal_and_degraded_states() -> None:
    now = [0.0]
    mon = HealthMonitor(clock=lambda: now[0])
    mon.register(SubsystemConfig("gps", timeout_s=2.0, degraded_action=FailsafeAction.HOVER))

    states, action = mon.evaluate()
    assert states == {"gps": HealthState.NOMINAL}
    assert action == FailsafeAction.NONE

    now[0] = 1.0
    mon.heartbeat("gps", degraded=True)
    states, action = mon.evaluate()
    assert states == {"gps": HealthState.DEGRADED}
    assert action == FailsafeAction.HOVER


def test_timeout_escalates_to_highest_severity_and_recovers() -> None:
    now = [0.0]
    mon = HealthMonitor(clock=lambda: now[0])
    mon.register(SubsystemConfig("comms", timeout_s=1.0, failed_action=FailsafeAction.RTL))
    mon.register(SubsystemConfig("battery", timeout_s=2.0, failed_action=FailsafeAction.LAND))

    now[0] = 2.5
    states, action = mon.evaluate()
    assert states == {"comms": HealthState.FAILED, "battery": HealthState.FAILED}
    assert action == FailsafeAction.LAND

    mon.heartbeat("comms")
    mon.heartbeat("battery")
    states, action = mon.evaluate()
    assert states == {"comms": HealthState.NOMINAL, "battery": HealthState.NOMINAL}
    assert action == FailsafeAction.NONE


def test_unknown_subsystem_raises() -> None:
    mon = HealthMonitor()
    with pytest.raises(KeyError):
        mon.heartbeat("imu")
