"""Base-32 Geohash encoder, decoder, and bounding-box error margin codec."""

from __future__ import annotations

from dataclasses import dataclass
import math

BASE32 = "0123456789bcdefghjkmnpqrstuvwxyz"
_BASE32_MAP = {ch: idx for idx, ch in enumerate(BASE32)}
MAX_PRECISION = 12


@dataclass(frozen=True)
class GeohashBbox:
    lat: float
    lon: float
    lat_err: float
    lon_err: float


def encode(lat: float, lon: float, precision: int = 8) -> str:
    if not (math.isfinite(lat) and math.isfinite(lon)) or not (-90.0 <= lat <= 90.0) or not (-180.0 <= lon <= 180.0):
        raise ValueError("Invalid latitude or longitude")
    if not isinstance(precision, int) or isinstance(precision, bool) or not (1 <= precision <= MAX_PRECISION):
        raise ValueError(f"Precision must be between 1 and {MAX_PRECISION}")
    lat_min, lat_max = -90.0, 90.0
    lon_min, lon_max = -180.0, 180.0
    out: list[str] = []
    is_lon, bit, ch_idx = True, 0, 0
    while len(out) < precision:
        if is_lon:
            mid = (lon_min + lon_max) * 0.5
            if lon >= mid:
                ch_idx = (ch_idx << 1) | 1
                lon_min = mid
            else:
                ch_idx <<= 1
                lon_max = mid
        else:
            mid = (lat_min + lat_max) * 0.5
            if lat >= mid:
                ch_idx = (ch_idx << 1) | 1
                lat_min = mid
            else:
                ch_idx <<= 1
                lat_max = mid
        is_lon = not is_lon
        bit += 1
        if bit == 5:
            out.append(BASE32[ch_idx])
            bit = 0
            ch_idx = 0
    return "".join(out)


def decode(geohash: str) -> GeohashBbox:
    if not geohash:
        raise ValueError("Geohash must not be empty")
    lat_min, lat_max = -90.0, 90.0
    lon_min, lon_max = -180.0, 180.0
    is_lon = True
    for ch in geohash.lower():
        if ch not in _BASE32_MAP:
            raise ValueError(f"Invalid geohash character: {ch!r}")
        bits = _BASE32_MAP[ch]
        for shift in range(4, -1, -1):
            bit = (bits >> shift) & 1
            if is_lon:
                mid = (lon_min + lon_max) * 0.5
                lon_min, lon_max = (mid, lon_max) if bit else (lon_min, mid)
            else:
                mid = (lat_min + lat_max) * 0.5
                lat_min, lat_max = (mid, lat_max) if bit else (lat_min, mid)
            is_lon = not is_lon
    return GeohashBbox(
        lat=(lat_min + lat_max) * 0.5,
        lon=(lon_min + lon_max) * 0.5,
        lat_err=(lat_max - lat_min) * 0.5,
        lon_err=(lon_max - lon_min) * 0.5,
    )
