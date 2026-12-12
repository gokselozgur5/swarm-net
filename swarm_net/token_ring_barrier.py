from dataclasses import dataclass
from enum import Enum
import math


class BarrierState(str, Enum):
    """Release state of the token-ring phase barrier."""

    WAITING = "waiting"
    RELEASED_BY_QUORUM = "released_by_quorum"
    RELEASED_BY_TIMEOUT = "released_by_timeout"


@dataclass(frozen=True)
class BarrierConfig:
    """Configuration for the distributed token-ring phase barrier."""

    quorum_size: int
    timeout_sec: float


def _require_finite_time(time_sec: float) -> None:
    if not math.isfinite(time_sec):
        raise ValueError("time_sec must be finite")


class TokenRingBarrier:
    """Deterministic phase-synchronization barrier with quorum and timeout release."""

    def __init__(self, config: BarrierConfig, start_time_sec: float = 0.0) -> None:
        if not math.isfinite(config.quorum_size):
            raise ValueError("quorum_size must be finite")
        if config.quorum_size <= 0:
            raise ValueError("quorum_size must be positive")
        if not math.isfinite(config.timeout_sec) or config.timeout_sec <= 0.0:
            raise ValueError("timeout_sec must be finite and positive")
        _require_finite_time(start_time_sec)
        self.config = config
        self.phase: int = 0
        self._arrived: set[int] = set()
        self._phase_start_sec: float = start_time_sec

    @property
    def arrived_count(self) -> int:
        return len(self._arrived)

    def poll(self, now_sec: float) -> BarrierState:
        _require_finite_time(now_sec)
        if len(self._arrived) >= self.config.quorum_size:
            return BarrierState.RELEASED_BY_QUORUM
        if now_sec - self._phase_start_sec >= self.config.timeout_sec:
            return BarrierState.RELEASED_BY_TIMEOUT
        return BarrierState.WAITING

    def arrive(self, node_id: int, now_sec: float) -> BarrierState:
        _require_finite_time(now_sec)
        self._arrived.add(node_id)
        state = self.poll(now_sec)
        if state != BarrierState.WAITING:
            self.advance_phase(now_sec)
        return state

    def advance_phase(self, now_sec: float) -> None:
        _require_finite_time(now_sec)
        self.phase += 1
        self._arrived.clear()
        self._phase_start_sec = now_sec
