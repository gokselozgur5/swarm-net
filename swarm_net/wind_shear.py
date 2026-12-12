"""3D wind shear and gust alert estimation."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from math import hypot, isfinite
from typing import Sequence


class ShearAlertLevel(str, Enum):
    """Alert severity for 3D wind shear and gust conditions."""

    NONE = "none"
    MODERATE = "moderate"
    SEVERE = "severe"
    EXTREME = "extreme"


@dataclass(frozen=True)
class WindSample3D:
    """Single 3D wind velocity sample at a given altitude and time."""

    vx: float
    vy: float
    vz: float
    altitude_m: float
    timestamp_s: float


@dataclass(frozen=True)
class ShearThresholds:
    """Thresholds for vertical shear (1/s) and horizontal gust delta (m/s)."""

    moderate_shear_s: float = 0.05
    severe_shear_s: float = 0.10
    extreme_shear_s: float = 0.18
    gust_delta_mps: float = 6.0
    min_altitude_delta_m: float = 1.0


@dataclass(frozen=True)
class WindShearReport:
    """Estimated wind shear metrics and resulting alert level."""

    vertical_shear_s: float
    gust_delta_mps: float
    alert_level: ShearAlertLevel


def _validate_samples(samples: Sequence[WindSample3D]) -> None:
    """Validate that all WindSample3D numeric fields are finite."""
    for s in samples:
        if not (
            isfinite(s.vx)
            and isfinite(s.vy)
            and isfinite(s.vz)
            and isfinite(s.altitude_m)
            and isfinite(s.timestamp_s)
        ):
            raise ValueError("WindSample3D fields must be finite")


def compute_vertical_shear(
    samples: Sequence[WindSample3D],
    min_altitude_delta_m: float = 1.0,
) -> float:
    """Return peak 3D vertical wind shear magnitude in 1/s across altitude pairs."""
    if not isfinite(min_altitude_delta_m) or min_altitude_delta_m <= 0.0:
        raise ValueError("min_altitude_delta_m must be finite and > 0.0")
    _validate_samples(samples)
    if len(samples) < 2:
        return 0.0
    ordered = sorted(samples, key=lambda s: s.altitude_m)
    peak_shear = 0.0
    for prev, curr in zip(ordered, ordered[1:]):
        dz = curr.altitude_m - prev.altitude_m
        if dz < min_altitude_delta_m:
            continue
        dv = hypot(curr.vx - prev.vx, curr.vy - prev.vy, curr.vz - prev.vz)
        shear = dv / dz
        if shear > peak_shear:
            peak_shear = shear
    return peak_shear


def compute_horizontal_gust_delta(samples: Sequence[WindSample3D]) -> float:
    """Return horizontal wind speed spread (max - min) in m/s."""
    _validate_samples(samples)
    if len(samples) < 2:
        return 0.0
    speeds = [hypot(s.vx, s.vy) for s in samples]
    return max(speeds) - min(speeds)


def classify_wind_shear(
    vertical_shear_s: float,
    gust_delta_mps: float,
    thresholds: ShearThresholds | None = None,
) -> ShearAlertLevel:
    """Classify wind shear severity from vertical shear and horizontal gust delta."""
    if not (isfinite(vertical_shear_s) and isfinite(gust_delta_mps)):
        raise ValueError("vertical_shear_s and gust_delta_mps must be finite")
    cfg = thresholds or ShearThresholds()
    if not isfinite(cfg.extreme_shear_s):
        raise ValueError("extreme_shear_s must be finite")
    if not isfinite(cfg.severe_shear_s):
        raise ValueError("severe_shear_s must be finite")
    if not isfinite(cfg.moderate_shear_s):
        raise ValueError("moderate_shear_s must be finite")
    if not isfinite(cfg.gust_delta_mps):
        raise ValueError("gust_delta_mps must be finite")
    if vertical_shear_s >= cfg.extreme_shear_s:
        return ShearAlertLevel.EXTREME
    if vertical_shear_s >= cfg.severe_shear_s or gust_delta_mps >= cfg.gust_delta_mps * 1.5:
        return ShearAlertLevel.SEVERE
    if vertical_shear_s >= cfg.moderate_shear_s or gust_delta_mps >= cfg.gust_delta_mps:
        return ShearAlertLevel.MODERATE
    return ShearAlertLevel.NONE


def assess_wind_shear(
    samples: Sequence[WindSample3D],
    thresholds: ShearThresholds | None = None,
) -> WindShearReport:
    """Compute vertical shear, horizontal gust delta, and alert classification."""
    cfg = thresholds or ShearThresholds()
    vertical_shear = compute_vertical_shear(
        samples,
        min_altitude_delta_m=cfg.min_altitude_delta_m,
    )
    gust_delta = compute_horizontal_gust_delta(samples)
    alert_level = classify_wind_shear(vertical_shear, gust_delta, cfg)
    return WindShearReport(
        vertical_shear_s=vertical_shear,
        gust_delta_mps=gust_delta,
        alert_level=alert_level,
    )
