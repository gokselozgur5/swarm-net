"""NMEA-0183 GGA sentence XOR checksum verifier and GPS fix parser."""

from dataclasses import dataclass
import math


class NmeaError(ValueError):
    """Raised when an NMEA-0183 sentence fails framing, checksum, or field parsing."""


@dataclass(frozen=True)
class GgaFix:
    utc_time: str
    latitude_deg: float
    longitude_deg: float
    fix_quality: int
    satellites: int
    hdop: float
    altitude_m: float


def validate_framing_and_checksum(sentence: str) -> str:
    """Validate `$...*HH` framing and XOR checksum, returning payload before `*`."""
    trimmed = sentence.strip()
    if not trimmed.startswith("$") or "*" not in trimmed[1:]:
        raise NmeaError("malformed NMEA framing")
    payload, hex_csum = trimmed[1:].split("*", 1)
    if len(hex_csum) != 2:
        raise NmeaError("malformed NMEA checksum length")
    try:
        expected = int(hex_csum, 16)
    except ValueError as exc:
        raise NmeaError("invalid hex checksum") from exc
    actual = 0
    for ch in payload.encode("ascii"):
        actual ^= ch
    if actual != expected:
        raise NmeaError("checksum mismatch")
    return payload


def ddmm_to_decimal_deg(raw: str, hemi: str) -> float:
    """Convert NMEA DDMM.MMMM coordinate and hemisphere to signed decimal degrees."""
    try:
        val = float(raw)
    except ValueError as exc:
        raise NmeaError("invalid coordinate") from exc
    if not math.isfinite(val) or val < 0.0:
        raise NmeaError("invalid coordinate")
    degrees = math.floor(val / 100.0)
    minutes = val - degrees * 100.0
    if minutes >= 60.0:
        raise NmeaError("invalid coordinate minutes")
    dec = degrees + minutes / 60.0
    if hemi in ("N", "E"):
        return dec
    if hemi in ("S", "W"):
        return -dec
    raise NmeaError("invalid hemisphere")


def parse_nmea_gga(sentence: str) -> GgaFix:
    """Parse and verify a `$GPGGA` or `$GNGGA` NMEA-0183 sentence."""
    payload = validate_framing_and_checksum(sentence)
    fields = payload.split(",")
    if len(fields) < 15:
        raise NmeaError("invalid GGA field count")
    if fields[0] not in ("GPGGA", "GNGGA"):
        raise NmeaError("unsupported talker")
    try:
        return GgaFix(
            utc_time=fields[1],
            latitude_deg=ddmm_to_decimal_deg(fields[2], fields[3]),
            longitude_deg=ddmm_to_decimal_deg(fields[4], fields[5]),
            fix_quality=int(fields[6]),
            satellites=int(fields[7]),
            hdop=float(fields[8]),
            altitude_m=float(fields[9]),
        )
    except ValueError as exc:
        raise NmeaError("invalid numeric field") from exc
