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


def localize_jammer(
    measurements: list[RssiMeasurement],
    tx_power_1m_dbm: float = -30.0,
    path_loss_exponent: float = 2.5,
) -> tuple[float, float]:
    """Localize a 2D RF jammer emitter via weighted least-squares trilateration."""
    if len(measurements) < 3:
        raise ValueError("At least 3 measurements are required for localization")
    ref = measurements[0]
    d0 = estimate_distance_from_rssi(ref.rssi_dbm, tx_power_1m_dbm, path_loss_exponent)
    a11 = a12 = a22 = b1 = b2 = 0.0
    for m in measurements[1:]:
        di = estimate_distance_from_rssi(m.rssi_dbm, tx_power_1m_dbm, path_loss_exponent)
        w = max(1e-6, m.weight)
        ax, ay = 2.0 * (m.x - ref.x), 2.0 * (m.y - ref.y)
        rhs = (m.x**2 - ref.x**2) + (m.y**2 - ref.y**2) - (di**2 - d0**2)
        a11 += w * ax * ax
        a12 += w * ax * ay
        a22 += w * ay * ay
        b1 += w * ax * rhs
        b2 += w * ay * rhs
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-9:
        raise ValueError("Measurements are collinear or degenerate")
    return ((a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det)

