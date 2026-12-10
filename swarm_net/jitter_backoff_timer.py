"""Deterministic exponential backoff retry scheduler with jitter."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class BackoffConfig:
    """Configuration for exponential backoff with deterministic jitter."""

    base_ms: float
    max_ms: float
    factor: float = 2.0
    seed: int = 1


class JitterBackoffTimer:
    """Deterministic exponential backoff scheduler with full/decorrelated jitter."""

    def __init__(self, config: BackoffConfig) -> None:
        if not math.isfinite(config.base_ms) or config.base_ms <= 0.0:
            raise ValueError("base_ms must be finite and positive")
        if not math.isfinite(config.max_ms) or config.max_ms <= 0.0:
            raise ValueError("max_ms must be finite and positive")
        if not math.isfinite(config.factor) or config.factor < 1.0:
            raise ValueError("factor must be finite and >= 1.0")
        if config.max_ms < config.base_ms:
            raise ValueError("max_ms must be >= base_ms")
        self.config = config
        self.attempt = 0
        self._rng_state = (config.seed & 0xFFFFFFFFFFFFFFFF) or 0x9E3779B97F4A7C15
        self._last_delay_ms = config.base_ms

    def reset(self) -> None:
        """Reset attempt counter and decorrelated state."""
        self.attempt = 0
        self._last_delay_ms = self.config.base_ms

    def _next_unit(self) -> float:
        x = self._rng_state
        x ^= (x << 13) & 0xFFFFFFFFFFFFFFFF
        x ^= x >> 7
        x ^= (x << 17) & 0xFFFFFFFFFFFFFFFF
        self._rng_state = x
        return (x >> 11) / ((1 << 53) - 1)

    def next_full_jitter(self) -> float:
        """Return capped exponential delay with uniform full jitter in [0, cap]."""
        cap = min(self.config.base_ms * (self.config.factor ** min(self.attempt, 62)), self.config.max_ms)
        self.attempt += 1
        delay = cap * self._next_unit()
        self._last_delay_ms = delay
        return delay

    def next_decorrelated_jitter(self) -> float:
        """Return decorrelated jitter bounded between base_ms and max_ms."""
        upper = min(self._last_delay_ms * self.config.factor, self.config.max_ms)
        low = min(self.config.base_ms, upper)
        self.attempt += 1
        delay = low + (upper - low) * self._next_unit()
        self._last_delay_ms = delay
        return delay
