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


@pytest.mark.parametrize("first", ["battery", "comms"])
def test_timeout_escalates_to_highest_severity_and_recovers(first: str) -> None:
    now = [0.0]
    mon = HealthMonitor(clock=lambda: now[0])
    battery = SubsystemConfig("battery", timeout_s=2.0, failed_action=FailsafeAction.LAND)
    comms = SubsystemConfig("comms", timeout_s=1.0, failed_action=FailsafeAction.RTL)
    for config in ((battery, comms) if first == "battery" else (comms, battery)):
        mon.register(config)

    now[0] = 2.5
    states, action = mon.evaluate()
    assert states == {"comms": HealthState.FAILED, "battery": HealthState.FAILED}
    assert action == FailsafeAction.LAND

    mon.heartbeat("comms", degraded=True)
    states, action = mon.evaluate()
    assert states == {"comms": HealthState.DEGRADED, "battery": HealthState.FAILED}
    assert action == FailsafeAction.LAND

    mon.heartbeat("comms")
    mon.heartbeat("battery")
    states, action = mon.evaluate()
    assert states == {"comms": HealthState.NOMINAL, "battery": HealthState.NOMINAL}
    assert action == FailsafeAction.NONE


def test_default_clock_times_out_silent_subsystem_then_recovers(monkeypatch: pytest.MonkeyPatch) -> None:
    now = [0.0]
    monkeypatch.setattr("swarm_net.health_monitor.time.monotonic", lambda: now[0])
    mon = HealthMonitor()
    mon.register(SubsystemConfig("display", timeout_s=1.0, failed_action=FailsafeAction.WARN))

    now[0] = 5.0
    states, action = mon.evaluate()
    assert states == {"display": HealthState.FAILED}
    assert action == FailsafeAction.WARN

    mon.heartbeat("display")
    states, action = mon.evaluate()
    assert states == {"display": HealthState.NOMINAL}
    assert action == FailsafeAction.NONE


def test_unknown_subsystem_raises() -> None:
    mon = HealthMonitor()
    with pytest.raises(KeyError):
        mon.heartbeat("imu")


def test_identical_reregistration_keeps_failed_state() -> None:
    now = [0.0]
    mon = HealthMonitor(clock=lambda: now[0])
    config = SubsystemConfig("display", timeout_s=1.0, failed_action=FailsafeAction.RTL)
    mon.register(config)
    now[0] = 2.0
    states, action = mon.evaluate()
    assert states == {"display": HealthState.FAILED}
    assert action == FailsafeAction.RTL

    mon.register(config)
    states, action = mon.evaluate()
    assert states == {"display": HealthState.FAILED}
    assert action == FailsafeAction.RTL


@pytest.mark.parametrize(
    "timeout_s",
    [float("nan"), float("inf"), float("-inf"), -1.0, 0.0],
)
def test_register_rejects_non_positive_or_non_finite_timeout(timeout_s: float) -> None:
    now = [0.0]
    mon = HealthMonitor(clock=lambda: now[0])
    with pytest.raises(ValueError, match="timeout_s"):
        mon.register(
            SubsystemConfig("display", timeout_s=timeout_s, failed_action=FailsafeAction.NONE)
        )
    now[0] = 100.0
    states, action = mon.evaluate()
    assert states == {}
    assert action == FailsafeAction.NONE


@pytest.mark.parametrize(
    "timeout_s",
    [float("nan"), float("inf"), float("-inf"), -1.0, 0.0],
)
def test_invalid_timeout_leaves_previous_registration(timeout_s: float) -> None:
    now = [0.0]
    mon = HealthMonitor(clock=lambda: now[0])
    mon.register(SubsystemConfig("display", timeout_s=1.0, failed_action=FailsafeAction.WARN))
    with pytest.raises(ValueError, match="timeout_s"):
        mon.register(
            SubsystemConfig("display", timeout_s=timeout_s, failed_action=FailsafeAction.LAND)
        )
    now[0] = 0.4
    mon.heartbeat("display")
    states, action = mon.evaluate()
    assert states["display"] == HealthState.NOMINAL
    assert action == FailsafeAction.NONE
    now[0] = 1.5
    states, action = mon.evaluate()
    assert states["display"] == HealthState.FAILED
    assert action == FailsafeAction.WARN


def test_conflicting_reregistration_keeps_failed_state() -> None:
    now = [0.0]
    mon = HealthMonitor(clock=lambda: now[0])
    mon.register(SubsystemConfig("display", timeout_s=1.0, failed_action=FailsafeAction.RTL))
    now[0] = 2.0
    mon.evaluate()
    with pytest.raises(ValueError):
        mon.register(SubsystemConfig("display", timeout_s=5.0, failed_action=FailsafeAction.LAND))
    states, action = mon.evaluate()
    assert states == {"display": HealthState.FAILED}
    assert action == FailsafeAction.RTL


def test_non_finite_clock_raises_and_finite_timeout_fails_over() -> None:
    now = [0.0]
    mon = HealthMonitor(clock=lambda: now[0])
    mon.register(SubsystemConfig("gps", timeout_s=1.0, failed_action=FailsafeAction.RTL))
    now[0] = float("nan")
    with pytest.raises(ValueError):
        mon.evaluate()
    status = mon._subsystems["gps"]
    assert status.fault_count == 0
    assert status.state == HealthState.NOMINAL
    assert status.last_heartbeat == 0.0

    now[0] = 0.0
    fresh = HealthMonitor(clock=lambda: now[0])
    fresh.register(SubsystemConfig("gps", timeout_s=1.0, failed_action=FailsafeAction.RTL))
    now[0] = 1.1
    states, action = fresh.evaluate()
    assert states == {"gps": HealthState.FAILED}
    assert action == FailsafeAction.RTL
    assert fresh._subsystems["gps"].fault_count == 1

    now[0] = float("nan")
    blocked = HealthMonitor(clock=lambda: now[0])
    with pytest.raises(ValueError):
        blocked.register(SubsystemConfig("gps", timeout_s=1.0, failed_action=FailsafeAction.RTL))
    assert blocked._subsystems == {}

    now[0] = 0.0
    beating = HealthMonitor(clock=lambda: now[0])
    beating.register(SubsystemConfig("gps", timeout_s=1.0, failed_action=FailsafeAction.RTL))
    now[0] = float("nan")
    with pytest.raises(ValueError):
        beating.heartbeat("gps")
    assert beating._subsystems["gps"].last_heartbeat == 0.0
