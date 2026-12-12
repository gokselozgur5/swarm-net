"""Unit tests for Closed/Open/HalfOpen telemetry circuit breaker FSM."""

import math
import pytest

from swarm_net.circuit_breaker_fsm import (
    CircuitBreakerConfig,
    CircuitBreakerFsm,
    CircuitState,
)


def test_config_validation() -> None:
    with pytest.raises(ValueError, match="failure_threshold"):
        CircuitBreakerFsm(CircuitBreakerConfig(failure_threshold=0, cooldown_secs=5.0))
    for bad in (0.0, -1.0, math.nan, math.inf):
        with pytest.raises(ValueError, match="cooldown_secs"):
            CircuitBreakerFsm(CircuitBreakerConfig(failure_threshold=2, cooldown_secs=bad))


def test_closed_open_half_open_recovery_and_reopen() -> None:
    fsm = CircuitBreakerFsm(CircuitBreakerConfig(failure_threshold=2, cooldown_secs=10.0))
    assert fsm.allow_request(0.0)
    fsm.record_failure(1.0)
    assert fsm.state == CircuitState.CLOSED
    fsm.record_success()
    assert fsm.consecutive_failures == 0

    fsm.record_failure(2.0)
    fsm.record_failure(3.0)
    assert fsm.state == CircuitState.OPEN
    assert not fsm.allow_request(12.9)
    assert fsm.allow_request(13.0)
    assert fsm.state == CircuitState.HALF_OPEN
    assert not fsm.allow_request(13.5)

    fsm.record_failure(14.0)
    assert fsm.state == CircuitState.OPEN
    assert fsm.allow_request(24.0)
    fsm.record_success()
    assert fsm.state == CircuitState.CLOSED


def test_record_failure_rejects_non_finite_open_time() -> None:
    fsm = CircuitBreakerFsm(CircuitBreakerConfig(failure_threshold=1, cooldown_secs=1.0))
    with pytest.raises(ValueError):
        fsm.record_failure(float("nan"))
    assert fsm.state == CircuitState.CLOSED
    assert fsm.consecutive_failures == 0

    fsm.record_failure(0.0)
    assert fsm.allow_request(1.0) is True
    assert fsm.state == CircuitState.HALF_OPEN

    fsm.record_failure(0.0)
    assert fsm.allow_request(0.9) is False
    assert fsm.state == CircuitState.OPEN


def test_nan_failure_threshold_rejected_and_one_opens() -> None:
    with pytest.raises(ValueError, match="failure_threshold"):
        CircuitBreakerFsm(
            CircuitBreakerConfig(failure_threshold=float("nan"), cooldown_secs=1.0)
        )
    fsm = CircuitBreakerFsm(CircuitBreakerConfig(failure_threshold=1, cooldown_secs=1.0))
    fsm.record_failure(0.0)
    assert fsm.state == CircuitState.OPEN
