"""Predictive failover telemetry trend analyzer for swarm links."""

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
