"""Predictive failover telemetry trend analyzer for swarm links."""

import math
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
        fields = (
            sample.timestamp,
            sample.battery_pct,
            sample.rssi_dbm,
            sample.packet_loss,
        )
        if not all(math.isfinite(value) for value in fields):
            raise ValueError("telemetry sample fields must be finite")
        self._history[drone_id].append(sample)

    def evaluate(self, drone_id: str) -> FailoverPrediction:
        """Evaluate current window and predict imminent link loss."""
        samples = list(self._history.get(drone_id, ()))
        if not samples:
            return FailoverPrediction(drone_id, False, False, ())
        if not math.isfinite(self.config.min_battery_pct):
            raise ValueError("min_battery_pct must be finite")
        if not math.isfinite(self.config.min_rssi_dbm):
            raise ValueError("min_rssi_dbm must be finite")
        if not math.isfinite(self.config.max_packet_loss):
            raise ValueError("max_packet_loss must be finite")
        if not math.isfinite(self.config.horizon_sec):
            raise ValueError("horizon_sec must be finite")
        times = [s.timestamp for s in samples]
        latest = samples[-1]
        reasons: list[str] = []
        ttfs: list[float] = []
        checks = [
            ("battery", [s.battery_pct for s in samples], latest.battery_pct, self.config.min_battery_pct, -1),
            ("rssi", [s.rssi_dbm for s in samples], latest.rssi_dbm, self.config.min_rssi_dbm, -1),
            ("packet_loss", [s.packet_loss for s in samples], latest.packet_loss, self.config.max_packet_loss, 1),
        ]
        for name, vals, cur, limit, direction in checks:
            if (direction < 0 and cur <= limit) or (direction > 0 and cur >= limit):
                reasons.append(f"{name}_threshold")
                ttfs.append(0.0)
                continue
            slope = compute_slope(times, vals)
            if (direction < 0 and slope < 0.0) or (direction > 0 and slope > 0.0):
                ttf = (limit - cur) / slope
                if 0.0 <= ttf <= self.config.horizon_sec:
                    reasons.append(f"{name}_trend")
                    ttfs.append(ttf)
        imminent = bool(reasons)
        min_ttf = min(ttfs) if ttfs else None
        return FailoverPrediction(drone_id, imminent, imminent, tuple(reasons), min_ttf)
