from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional


class LinkState(str, Enum):
    HEALTHY = "healthy"
    DEGRADED = "degraded"
    LOST = "lost"


@dataclass(frozen=True)
class HeartbeatTimeoutConfig:
    degraded_timeout_s: float
    lost_timeout_s: float
    recovery_count: int

    def __post_init__(self) -> None:
        if not math.isfinite(self.degraded_timeout_s) or self.degraded_timeout_s <= 0.0:
            raise ValueError("degraded_timeout_s must be finite and > 0")
        if not math.isfinite(self.lost_timeout_s) or self.lost_timeout_s <= self.degraded_timeout_s:
            raise ValueError("lost_timeout_s must be finite and > degraded_timeout_s")
        if self.recovery_count < 1:
            raise ValueError("recovery_count must be >= 1")


class HeartbeatTimeoutFsm:
    def __init__(self, config: HeartbeatTimeoutConfig, now_s: float) -> None:
        if not math.isfinite(now_s):
            raise ValueError("now_s must be finite")
        self.config = config
        self.state = LinkState.HEALTHY
        self._last_heartbeat_s = now_s
        self._recovery_hits = 0
        self._lost_since_s: Optional[float] = None

    def on_heartbeat(self, now_s: float) -> LinkState:
        if not math.isfinite(now_s) or now_s < self._last_heartbeat_s:
            raise ValueError("now_s must be finite and monotonic")
        self._last_heartbeat_s = now_s
        if self.state != LinkState.HEALTHY:
            self._recovery_hits += 1
            if self._recovery_hits >= self.config.recovery_count:
                self.state = LinkState.HEALTHY
                self._recovery_hits = 0
                self._lost_since_s = None
        return self.state

    def tick(self, now_s: float) -> LinkState:
        if not math.isfinite(now_s) or now_s < self._last_heartbeat_s:
            raise ValueError("now_s must be finite and monotonic")
        elapsed = now_s - self._last_heartbeat_s
        if elapsed >= self.config.lost_timeout_s:
            if self.state != LinkState.LOST:
                self._lost_since_s = self._last_heartbeat_s + self.config.lost_timeout_s
            self.state = LinkState.LOST
            self._recovery_hits = 0
        elif elapsed >= self.config.degraded_timeout_s and self.state == LinkState.HEALTHY:
            self.state = LinkState.DEGRADED
        return self.state

    def lost_duration_s(self, now_s: float) -> float:
        if self._lost_since_s is None or not math.isfinite(now_s) or now_s < self._lost_since_s:
            return 0.0
        return now_s - self._lost_since_s
