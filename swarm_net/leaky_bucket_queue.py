from __future__ import annotations

import math


class LeakyBucketQueue:
    """Deterministic leaky-bucket traffic-policing queue."""

    def __init__(self, capacity: float, drain_rate: float) -> None:
        if not math.isfinite(capacity) or capacity <= 0.0:
            raise ValueError("capacity must be finite and positive")
        if not math.isfinite(drain_rate) or drain_rate <= 0.0:
            raise ValueError("drain_rate must be finite and positive")
        self.capacity = float(capacity)
        self.drain_rate = float(drain_rate)
        self.level = 0.0
        self.dropped_count = 0
        self.accepted_count = 0

    def step_leak(self, dt: float) -> float:
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError("dt must be finite and non-negative")
        self.level = max(0.0, self.level - self.drain_rate * dt)
        return self.level

    def enqueue(self, packet_size: float, dt: float = 0.0) -> bool:
        if not math.isfinite(packet_size) or packet_size <= 0.0:
            raise ValueError("packet_size must be finite and positive")
        self.step_leak(dt)
        if self.level + packet_size <= self.capacity:
            self.level += packet_size
            self.accepted_count += 1
            return True
        self.dropped_count += 1
        return False

    def pressure_ratio(self) -> float:
        return min(1.0, max(0.0, self.level / self.capacity))
