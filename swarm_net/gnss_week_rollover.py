"""GPS 10-bit 1024-week rollover resolver and GPS-to-UTC epoch converter."""

from __future__ import annotations

from dataclasses import dataclass
import math

SECONDS_PER_WEEK = 604_800
GPS_EPOCH_UNIX_SEC = 315_964_800
GPS_WEEK_MODULO = 1024


@dataclass(frozen=True)
class GnssRolloverConfig:
    reference_week: int = 2295
    leap_seconds: int = 18


def validate_gnss_inputs(week: int, tow_sec: float, config: GnssRolloverConfig) -> None:
    if config.reference_week < 0:
        raise ValueError("reference_week must be non-negative")
    if not math.isfinite(config.reference_week):
        raise ValueError("reference_week must be finite")
    if not math.isfinite(config.leap_seconds):
        raise ValueError("leap_seconds must be finite")
    if not math.isfinite(week):
        raise ValueError("week must be finite")
    if week < 0:
        raise ValueError("week must be non-negative")
    if not math.isfinite(tow_sec) or tow_sec < 0.0 or tow_sec >= SECONDS_PER_WEEK:
        raise ValueError("tow_sec must be finite and in [0, 604800)")


def resolve_gps_week(week: int, reference_week: int) -> int:
    if reference_week < 0:
        raise ValueError("reference_week must be non-negative")
    if not math.isfinite(reference_week):
        raise ValueError("reference_week must be finite")
    if not math.isfinite(week):
        raise ValueError("week must be finite")
    if week < 0:
        raise ValueError("week must be non-negative")
    epoch_base = (reference_week // GPS_WEEK_MODULO) * GPS_WEEK_MODULO
    resolved = epoch_base + (week % GPS_WEEK_MODULO)
    if resolved < reference_week:
        resolved += GPS_WEEK_MODULO
    return resolved


def gps_to_utc_unix_sec(
    week: int,
    tow_sec: float,
    config: GnssRolloverConfig | None = None,
) -> float:
    cfg = config or GnssRolloverConfig()
    validate_gnss_inputs(week, tow_sec, cfg)
    full_week = resolve_gps_week(week, cfg.reference_week)
    gps_week_unix = GPS_EPOCH_UNIX_SEC + full_week * SECONDS_PER_WEEK
    return float(gps_week_unix) + float(tow_sec) - float(cfg.leap_seconds)
