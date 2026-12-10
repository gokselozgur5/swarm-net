"""Deterministic token-bucket telemetry bandwidth rate shaper."""

from __future__ import annotations

import math


class TokenBucketShaper:
    """Deterministic token-bucket rate limiter with fractional refill."""

    def __init__(self, capacity: float, refill_rate_per_sec: float) -> None:
        if not math.isfinite(capacity) or capacity <= 0.0:
            raise ValueError("capacity must be finite and positive")
        if not math.isfinite(refill_rate_per_sec) or refill_rate_per_sec <= 0.0:
            raise ValueError("refill_rate_per_sec must be finite and positive")
        self._capacity = float(capacity)
        self._refill_rate_per_sec = float(refill_rate_per_sec)
        self._tokens = float(capacity)

    @property
    def available_tokens(self) -> float:
        """Return currently available token count."""
        return self._tokens

    def refill(self, dt_sec: float) -> float:
        """Advance the bucket by ``dt_sec`` and cap tokens at capacity."""
        if not math.isfinite(dt_sec) or dt_sec < 0.0:
            raise ValueError("dt_sec must be finite and non-negative")
        self._tokens = min(
            self._capacity,
            self._tokens + dt_sec * self._refill_rate_per_sec,
        )
        return self._tokens

    def try_consume(self, amount: float, dt_sec: float = 0.0) -> bool:
        """Refill by ``dt_sec`` and consume ``amount`` tokens if available."""
        if not math.isfinite(amount) or amount <= 0.0:
            raise ValueError("amount must be finite and positive")
        self.refill(dt_sec)
        if amount > self._capacity or self._tokens < amount:
            return False
        self._tokens -= amount
        return True

    def time_until_available(self, amount: float) -> float:
        """Return seconds needed until ``amount`` tokens are available."""
        if not math.isfinite(amount) or amount <= 0.0:
            raise ValueError("amount must be finite and positive")
        if amount > self._capacity:
            return math.inf
        deficit = max(0.0, amount - self._tokens)
        return deficit / self._refill_rate_per_sec
