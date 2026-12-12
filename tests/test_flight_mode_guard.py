"""Unit tests for swarm_net.flight_mode_guard."""

import pytest

from swarm_net.flight_mode_guard import FlightMode, FlightModeGuard, SensorHealth


def test_allows_valid_transitions_when_sensors_healthy() -> None:
    guard = FlightModeGuard(FlightMode.MANUAL, SensorHealth.ALL, max_history=8)
    assert guard.request_mode(FlightMode.STABILIZE) == FlightMode.STABILIZE
    assert guard.request_mode(FlightMode.AUTO) == FlightMode.AUTO
    assert len(guard.history) == 2
    assert guard.history[0].is_failsafe is False


def test_blocks_transition_when_required_sensor_unhealthy() -> None:
    health = SensorHealth.IMU | SensorHealth.RC_LINK
    guard = FlightModeGuard(FlightMode.STABILIZE, health)
    with pytest.raises(ValueError):
        guard.request_mode(FlightMode.LOITER)
    assert guard.mode == FlightMode.STABILIZE
    assert guard.history == []


def test_downgrades_automatically_on_sensor_loss() -> None:
    guard = FlightModeGuard(FlightMode.LOITER, SensorHealth.ALL, max_history=4)
    downgraded = guard.update_health(SensorHealth.IMU | SensorHealth.RC_LINK)
    assert downgraded == FlightMode.STABILIZE
    assert guard.mode == FlightMode.STABILIZE
    assert guard.history[0].is_failsafe is True


def test_bounds_transition_history_to_max_history() -> None:
    guard = FlightModeGuard(FlightMode.MANUAL, SensorHealth.ALL, max_history=2)
    guard.request_mode(FlightMode.STABILIZE)
    guard.request_mode(FlightMode.ALT_HOLD)
    guard.request_mode(FlightMode.AUTO)
    assert len(guard.history) == 2
    assert guard.history[0].to_mode == FlightMode.ALT_HOLD
    assert guard.history[1].to_mode == FlightMode.AUTO


def test_rejects_non_finite_max_history_and_keeps_two_records() -> None:
    with pytest.raises(ValueError, match="max_history must be finite"):
        FlightModeGuard(FlightMode.MANUAL, SensorHealth.ALL, max_history=float("nan"))
    guard = FlightModeGuard(FlightMode.MANUAL, SensorHealth.ALL, max_history=2)
    guard.request_mode(FlightMode.STABILIZE)
    guard.request_mode(FlightMode.ALT_HOLD)
    guard.request_mode(FlightMode.LOITER)
    assert len(guard.history) == 2
    assert guard.max_history == 2
