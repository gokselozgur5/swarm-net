"""Predictive failover telemetry trend analyzer for swarm links."""

from collections import defaultdict, deque
from dataclasses import dataclass


@dataclass(frozen=True)
class TelemetrySample:
    """Single telemetry snapshot for a drone link."""

    timestamp: float
    battery_pct: float
    rssi_dbm: float
    packet_loss: float


@dataclass(frozen=True)
class FailoverConfig:
    """Thresholds and horizon for predictive link-loss detection."""

    window_size: int = 5
    horizon_sec: float = 10.0
    min_battery_pct: float = 15.0
    min_rssi_dbm: float = -85.0
    max_packet_loss: float = 0.35


@dataclass(frozen=True)
class FailoverPrediction:
    """Prediction result indicating whether proactive handoff is needed."""

    drone_id: str
    imminent_loss: bool
    trigger_handoff: bool
    reasons: tuple[str, ...]
    time_to_failure_sec: float | None = None


def compute_slope(times: list[float], values: list[float]) -> float:
    """Compute least-squares linear slope (dv/dt) for a metric series."""
    n = len(times)
    if n < 2:
        return 0.0
    t_mean = sum(times) / n
    v_mean = sum(values) / n
    denom = sum((t - t_mean) ** 2 for t in times)
    if denom == 0.0:
        return 0.0
    numer = sum((t - t_mean) * (v - v_mean) for t, v in zip(times, values))
    return numer / denom


class PredictiveFailoverAnalyzer:
    """Analyzes telemetry trends to predict link loss and trigger handoff."""

    def __init__(self, config: FailoverConfig | None = None) -> None:
        self.config = config or FailoverConfig()
        self._history: dict[str, deque[TelemetrySample]] = defaultdict(
            lambda: deque(maxlen=self.config.window_size)
        )

    def record(self, drone_id: str, sample: TelemetrySample) -> None:
        """Append a telemetry sample to the drone's sliding window."""
        self._history[drone_id].append(sample)
