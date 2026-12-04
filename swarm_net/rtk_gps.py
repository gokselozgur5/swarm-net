"""RTK-GPS NMEA GGA parser, fix quality classification, and baseline correction."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum


class FixQuality(IntEnum):
    """NMEA GGA GPS fix quality indicator."""

    INVALID = 0
    GPS = 1
    DGPS = 2
    PPS = 3
    RTK_FIXED = 4
    RTK_FLOAT = 5


@dataclass(frozen=True)
class GgaFix:
    """Parsed NMEA GGA position and quality fix."""

    utc_time: str
    lat_deg: float
    lon_deg: float
    quality: FixQuality
    satellites: int
    hdop: float
    alt_m: float


def nmea_checksum(sentence: str) -> int:
    """Compute XOR checksum over the NMEA payload between '$' and '*'."""
    body = sentence.lstrip("$").split("*", 1)[0]
    acc = 0
    for ch in body:
        acc ^= ord(ch)
    return acc


def _dm_to_deg(raw: str, hemi: str) -> float:
    """Convert NMEA ddmm.mmmm or dddmm.mmmm string to signed decimal degrees."""
    dot = raw.index(".")
    deg_digits = dot - 2
    deg = float(raw[:deg_digits])
    minutes = float(raw[deg_digits:])
    val = deg + minutes / 60.0
    return -val if hemi in ("S", "W") else val
