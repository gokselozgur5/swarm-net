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


def parse_gga(sentence: str) -> GgaFix:
    """Parse and validate an NMEA GGA sentence into a GgaFix."""
    line = sentence.strip()
    if "*" in line:
        payload, cs_hex = line.split("*", 1)
        if int(cs_hex[:2], 16) != nmea_checksum(payload):
            raise ValueError("NMEA checksum mismatch")
    else:
        payload = line
    fields = payload.split(",")
    if len(fields) < 10 or not fields[0].endswith("GGA"):
        raise ValueError("Invalid GGA sentence")
    return GgaFix(
        utc_time=fields[1],
        lat_deg=_dm_to_deg(fields[2], fields[3]),
        lon_deg=_dm_to_deg(fields[4], fields[5]),
        quality=FixQuality(int(fields[6])),
        satellites=int(fields[7]),
        hdop=float(fields[8]),
        alt_m=float(fields[9]),
    )
