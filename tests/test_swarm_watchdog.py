"""Unit tests for multi-subsystem heartbeat and deadman watchdog."""

import pytest

from swarm_net.swarm_watchdog import (
    RecoveryAction,
    SubsystemHealth,
    SubsystemPolicy,
    SwarmWatchdog,
)


def test_policy_and_input_validation() -> None:
    with pytest.raises(ValueError):
        SubsystemPolicy("", timeout_s=1.0)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=0.0)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=2.0, deadman_timeout_s=1.5)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=2.0, warning_ratio=0.0)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=2.0, recover_streak=0)
    with pytest.raises(ValueError):
        SubsystemPolicy("imu", timeout_s=2.0, escalation_ladder=())


def test_registration_and_monotonic_heartbeat() -> None:
    imu = SubsystemPolicy("imu", timeout_s=2.0)
    wd = SwarmWatchdog(default_policies=(imu,))
    wd.register_node("uav-1", timestamp_s=10.0)
    snap = wd.heartbeat("uav-1", "imu", timestamp_s=11.0)
    assert snap.health == SubsystemHealth.HEALTHY
    assert snap.current_action == RecoveryAction.NONE
    with pytest.raises(ValueError):
        wd.heartbeat("uav-1", "imu", timestamp_s=10.5)
    with pytest.raises(KeyError):
        wd.heartbeat("missing", "imu", timestamp_s=12.0)
    with pytest.raises(KeyError):
        wd.heartbeat("uav-1", "lidar", timestamp_s=12.0)


def test_per_subsystem_timeout_and_escalation_ladder() -> None:
    imu = SubsystemPolicy(
        "imu",
        timeout_s=2.0,
        deadman_timeout_s=6.0,
        warning_ratio=0.75,
        escalation_interval_s=1.0,
        escalation_ladder=(
            RecoveryAction.WARN,
            RecoveryAction.RESTART_SUBSYSTEM,
            RecoveryAction.RTL,
        ),
    )
    radio = SubsystemPolicy("radio", timeout_s=5.0, deadman_timeout_s=10.0)
    wd = SwarmWatchdog(default_policies=(imu, radio))
    wd.register_node("uav-1", timestamp_s=0.0)

    warn_events = wd.evaluate(1.6)
    assert len(warn_events) == 1
    assert warn_events[0].subsystem == "imu"
    assert warn_events[0].new_health == SubsystemHealth.DEGRADED
    assert warn_events[0].action == RecoveryAction.WARN

    t_events = wd.evaluate(2.2)
    assert len(t_events) == 1
    assert t_events[0].new_health == SubsystemHealth.TIMED_OUT
    assert t_events[0].action == RecoveryAction.WARN
    assert wd.snapshot("uav-1", "radio", 2.2).health == SubsystemHealth.HEALTHY

    esc_events = wd.evaluate(3.3)
    assert len(esc_events) == 1
    assert esc_events[0].escalation_level == 2
    assert esc_events[0].action == RecoveryAction.RESTART_SUBSYSTEM

    max_events = wd.evaluate(4.4)
    assert len(max_events) == 1
    assert max_events[0].escalation_level == 3
    assert max_events[0].action == RecoveryAction.RTL
    assert wd.evaluate(5.5) == []
