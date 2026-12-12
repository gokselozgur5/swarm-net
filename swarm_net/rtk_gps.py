"""RTK-GPS NMEA GGA parser, fix quality classification, and baseline correction."""

from __future__ import annotations

import math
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
    ESTIMATED = 6
    MANUAL = 7
    SIMULATION = 8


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
    if dot < 2:
        raise ValueError(f"Invalid NMEA coordinate: {raw!r}")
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
    quality = FixQuality(int(fields[6])) if fields[6] else FixQuality.INVALID
    has_pos = bool(fields[2] and fields[3] and fields[4] and fields[5])
    if not has_pos and quality != FixQuality.INVALID:
        raise ValueError("GGA sentence claims a fix with missing position")
    return GgaFix(
        utc_time=fields[1],
        lat_deg=_dm_to_deg(fields[2], fields[3]) if has_pos else math.nan,
        lon_deg=_dm_to_deg(fields[4], fields[5]) if has_pos else math.nan,
        quality=quality,
        satellites=int(fields[7]) if fields[7] else 0,
        hdop=float(fields[8]) if fields[8] else math.nan,
        alt_m=float(fields[9]) if fields[9] else math.nan,
    )


def apply_baseline_correction(
    fix: GgaFix,
    north_m: float,
    east_m: float,
    up_m: float = 0.0,
) -> GgaFix:
    """Apply local NEU baseline offset in meters to a GGA fix."""
    import math

    if not all(
        math.isfinite(v)
        for v in (fix.lat_deg, fix.lon_deg, north_m, east_m, up_m)
    ):
        raise ValueError("Fix coordinates and baseline offsets must be finite")

    earth_r = 6378137.0
    d_lat = math.degrees(north_m / earth_r)
    cos_lat = math.cos(math.radians(fix.lat_deg))
    if cos_lat < 1e-6:
        raise ValueError("latitude cosine must be at least 1e-6")
    d_lon = math.degrees(east_m / (earth_r * max(cos_lat, 1e-6)))
    return GgaFix(
        utc_time=fix.utc_time,
        lat_deg=fix.lat_deg + d_lat,
        lon_deg=fix.lon_deg + d_lon,
        quality=fix.quality,
        satellites=fix.satellites,
        hdop=fix.hdop,
        alt_m=fix.alt_m + up_m,
    )


def is_rtk_fixed(fix: GgaFix, min_sats: int = 8, max_hdop: float = 1.5) -> bool:
    """Return True when fix has RTK_FIXED quality within satellite and HDOP bounds."""
    return (
        fix.quality == FixQuality.RTK_FIXED
        and fix.satellites >= min_sats
        and 0.0 <= fix.hdop <= max_hdop
    )
