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
    if not (math.isfinite(rssi_dbm) and math.isfinite(tx_power_1m_dbm) and math.isfinite(path_loss_exponent)):
        raise ValueError("RSSI, tx_power_1m_dbm, and path_loss_exponent must be finite")
    if path_loss_exponent <= 0.0:
        raise ValueError("path_loss_exponent must be positive")
    exponent = (tx_power_1m_dbm - rssi_dbm) / (10.0 * path_loss_exponent)
    return max(0.1, math.pow(10.0, exponent))


def localize_jammer(
    measurements: list[RssiMeasurement],
    tx_power_1m_dbm: float = -30.0,
    path_loss_exponent: float = 2.5,
) -> tuple[float, float]:
    """Localize a 2D RF jammer emitter via order-invariant weighted least-squares trilateration."""
    rows: list[tuple[float, float, float, float]] = []
    for m in measurements:
        if not (math.isfinite(m.x) and math.isfinite(m.y) and math.isfinite(m.rssi_dbm) and math.isfinite(m.weight)):
            raise ValueError("Measurement coordinates, RSSI, and weight must be finite")
        if m.weight < 0.0:
            raise ValueError("Measurement weight must be non-negative")
        di = estimate_distance_from_rssi(m.rssi_dbm, tx_power_1m_dbm, path_loss_exponent)
        if m.weight > 0.0:
            rows.append((m.x, m.y, m.x**2 + m.y**2 - di**2, m.weight))
    if len(rows) < 3:
        raise ValueError("At least 3 positive-weight measurements are required for localization")
    all_equal_weight = len({w for *_, w in rows}) == 1
    if all_equal_weight:
        n = float(len(rows))
        mean_x = sum(x for x, _, _, _ in rows) / n
        mean_y = sum(y for _, y, _, _ in rows) / n
        mean_c = sum(c for _, _, c, _ in rows) / n
    else:
        total_w = sum(w for _, _, _, w in rows)
        mean_x = sum(w * x for x, _, _, w in rows) / total_w
        mean_y = sum(w * y for _, y, _, w in rows) / total_w
        mean_c = sum(w * c for _, _, c, w in rows) / total_w
    a11 = a12 = a22 = b1 = b2 = 0.0
    for x, y, c, w in rows:
        coeff = 1.0 if all_equal_weight else w
        ax, ay = 2.0 * (x - mean_x), 2.0 * (y - mean_y)
        rhs = c - mean_c
        a11 += coeff * ax * ax
        a12 += coeff * ax * ay
        a22 += coeff * ay * ay
        b1 += coeff * ax * rhs
        b2 += coeff * ay * rhs
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-9:
        raise ValueError("Measurements are collinear or degenerate")
    return ((a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det)

