"""Closed/Open/HalfOpen telemetry-link circuit breaker FSM."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class CircuitState(str, Enum):
    """Telemetry-link circuit breaker state."""

    CLOSED = "closed"
    OPEN = "open"
    HALF_OPEN = "half_open"


@dataclass(frozen=True)
class CircuitBreakerConfig:
    """Configuration for the telemetry-link circuit breaker FSM."""

    failure_threshold: int
    cooldown_secs: float


class CircuitBreakerFsm:
    """Closed/Open/HalfOpen circuit breaker FSM."""

    def __init__(self, config: CircuitBreakerConfig) -> None:
        if not math.isfinite(config.failure_threshold):
            raise ValueError("failure_threshold must be finite")
        if config.failure_threshold <= 0:
            raise ValueError("failure_threshold must be positive")
        if not math.isfinite(config.cooldown_secs) or config.cooldown_secs <= 0.0:
            raise ValueError("cooldown_secs must be finite and positive")
        self._config = config
        self._state = CircuitState.CLOSED
        self._consecutive_failures = 0
        self._opened_at_secs: float | None = None
        self._probe_in_flight = False

    @property
    def state(self) -> CircuitState:
        """Returns the current circuit state."""
        return self._state

    @property
    def consecutive_failures(self) -> int:
        """Returns the current consecutive failure count."""
        return self._consecutive_failures

    def allow_request(self, now_secs: float) -> bool:
        """Returns True if a request is permitted at now_secs."""
        if self._state == CircuitState.CLOSED:
            return True
        if self._state == CircuitState.OPEN:
            if (
                self._opened_at_secs is not None
                and math.isfinite(now_secs)
                and (now_secs - self._opened_at_secs) >= self._config.cooldown_secs
            ):
                self._state = CircuitState.HALF_OPEN
                self._probe_in_flight = True
                return True
            return False
        if self._probe_in_flight:
            return False
        self._probe_in_flight = True
        return True

    def record_success(self) -> None:
        """Records a successful request, closing the circuit from HalfOpen."""
        self._consecutive_failures = 0
        if self._state == CircuitState.HALF_OPEN:
            self._state = CircuitState.CLOSED
            self._opened_at_secs = None
            self._probe_in_flight = False

    def record_failure(self, now_secs: float) -> None:
        """Records a failed request, opening the circuit when threshold is reached."""
        if not math.isfinite(now_secs):
            raise ValueError("now_secs must be finite")
        self._consecutive_failures += 1
        should_open = (
            self._consecutive_failures >= self._config.failure_threshold
            if self._state == CircuitState.CLOSED
            else True
        )
        if should_open:
            self._state = CircuitState.OPEN
            self._opened_at_secs = now_secs
            self._probe_in_flight = False
