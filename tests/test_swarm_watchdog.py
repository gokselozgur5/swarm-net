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
