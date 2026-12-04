"""RSSI-based RF jammer emitter localization using log-distance trilateration."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RssiMeasurement:
    """Single RF jammer RSSI observation from a swarm node."""

    x: float
    y: float
    rssi_dbm: float
    weight: float = 1.0


def estimate_distance_from_rssi(
    rssi_dbm: float,
    tx_power_1m_dbm: float = -30.0,
    path_loss_exponent: float = 2.5,
) -> float:
    """Estimate emitter distance in meters from received signal strength."""
    if path_loss_exponent <= 0.0:
        raise ValueError("path_loss_exponent must be positive")
    exponent = (tx_power_1m_dbm - rssi_dbm) / (10.0 * path_loss_exponent)
    return max(0.1, math.pow(10.0, exponent))
