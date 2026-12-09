"""GNSS satellite geometry DOP evaluator."""

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class SatGeometry:
    elevation_deg: float
    azimuth_deg: float


@dataclass(frozen=True)
class DopMetrics:
    gdop: float
    pdop: float
    hdop: float
    vdop: float


def _invert_4x4(a: list[list[float]]) -> list[list[float]]:
    m = [row[:] for row in a]
    inv = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for col in range(4):
        piv = max(range(col, 4), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            raise ValueError("singular satellite geometry")
        m[col], m[piv] = m[piv], m[col]
        inv[col], inv[piv] = inv[piv], inv[col]
        diag = m[col][col]
        for j in range(4):
            m[col][j] /= diag
            inv[col][j] /= diag
        for r in range(4):
            if r != col:
                f = m[r][col]
                for j in range(4):
                    m[r][j] -= f * m[col][j]
                    inv[r][j] -= f * inv[col][j]
    return inv


def evaluate_dop(sats: Sequence[SatGeometry]) -> DopMetrics:
    """Compute GDOP, PDOP, HDOP, and VDOP from satellite elevation/azimuth angles."""
    if len(sats) < 4:
        raise ValueError("at least 4 satellites are required")
    n = [[0.0] * 4 for _ in range(4)]
    for s in sats:
        if not (math.isfinite(s.elevation_deg) and math.isfinite(s.azimuth_deg)):
            raise ValueError("non-finite satellite angle")
        el, az = math.radians(s.elevation_deg), math.radians(s.azimuth_deg)
        row = [math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el), 1.0]
        for i in range(4):
            for j in range(4):
                n[i][j] += row[i] * row[j]
    inv = _invert_4x4(n)
    return DopMetrics(
        gdop=math.sqrt(max(0.0, inv[0][0] + inv[1][1] + inv[2][2] + inv[3][3])),
        pdop=math.sqrt(max(0.0, inv[0][0] + inv[1][1] + inv[2][2])),
        hdop=math.sqrt(max(0.0, inv[0][0] + inv[1][1])),
        vdop=math.sqrt(max(0.0, inv[2][2])),
    )
