"""Celestial sun-compass True North heading estimator for UAV navigation."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import math
from typing import Sequence


def wrap_deg_360(angle_deg: float) -> float:
    """Wrap finite angle in degrees into [0, 360)."""
    if not math.isfinite(angle_deg):
        raise ValueError("angle_deg must be finite")
    wrapped = angle_deg % 360.0
    return 0.0 if wrapped == 360.0 else wrapped


def wrap_deg_180(angle_deg: float) -> float:
    """Wrap finite angle in degrees into [-180, 180)."""
    if not math.isfinite(angle_deg):
        raise ValueError("angle_deg must be finite")
    if -180.0 <= angle_deg < 180.0:
        return angle_deg
    wrapped = ((angle_deg + 180.0) % 360.0) - 180.0
    if wrapped >= 180.0:
        wrapped -= 360.0
    return wrapped


@dataclass(frozen=True)
class SunCompassConfig:
    """Thresholds for solar horizon, zenith conditioning, and elevation residual."""

    min_elevation_deg: float = 2.0
    max_elevation_deg: float = 85.0
    max_elevation_error_deg: float = 10.0


def validate_sun_compass_config(cfg: SunCompassConfig) -> None:
    """Validate solar compass threshold parameters."""
    if not (-5.0 <= cfg.min_elevation_deg < cfg.max_elevation_deg <= 89.9):
        raise ValueError("Require -5.0 <= min_elevation_deg < max_elevation_deg <= 89.9")
    if not (math.isfinite(cfg.max_elevation_error_deg) and cfg.max_elevation_error_deg > 0.0):
        raise ValueError("max_elevation_error_deg must be finite and positive")


@dataclass(frozen=True)
class SolarPosition:
    """True-horizon solar azimuth clockwise from North and elevation in degrees."""

    azimuth_deg: float
    elevation_deg: float
    declination_deg: float


@dataclass(frozen=True)
class SunObservation:
    """Body-frame sun angle measurement with optional roll and pitch in degrees."""

    body_azimuth_deg: float
    body_elevation_deg: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    weight: float = 1.0


@dataclass(frozen=True)
class SunHeadingEstimate:
    """Estimated True North heading and geometric validity diagnostics."""

    heading_deg: float
    confidence: float
    valid: bool
    reason: str
    solar_azimuth_deg: float
    solar_elevation_deg: float
    elevation_error_deg: float


def julian_date(utc_dt: datetime) -> float:
    """Convert a UTC (or naive treated as UTC) datetime to astronomical Julian Date."""
    dt = utc_dt.replace(tzinfo=timezone.utc) if utc_dt.tzinfo is None else utc_dt.astimezone(timezone.utc)
    return dt.timestamp() / 86400.0 + 2440587.5


def compute_solar_position(lat_deg: float, lon_deg: float, utc_dt: datetime) -> SolarPosition:
    """Compute True North solar azimuth and elevation via Meeus solar ephemeris."""
    if not (math.isfinite(lat_deg) and -90.0 <= lat_deg <= 90.0):
        raise ValueError("lat_deg must be finite and in [-90, 90]")
    if not (math.isfinite(lon_deg) and -180.0 <= lon_deg <= 180.0):
        raise ValueError("lon_deg must be finite and in [-180, 180]")
    days_j2000 = julian_date(utc_dt) - 2451545.0
    t_jc = days_j2000 / 36525.0
    mean_lon = (280.46646 + t_jc * (36000.76983 + 0.0003032 * t_jc)) % 360.0
    anom_rad = math.radians((357.52911 + t_jc * (35999.05029 - 0.0001537 * t_jc)) % 360.0)
    eq_center = (
        (1.914602 - t_jc * (0.004817 + 0.000014 * t_jc)) * math.sin(anom_rad)
        + (0.019993 - 0.000101 * t_jc) * math.sin(2.0 * anom_rad)
        + 0.000289 * math.sin(3.0 * anom_rad)
    )
    omega_rad = math.radians(125.04 - 1934.136 * t_jc)
    app_lon = math.radians(mean_lon + eq_center - 0.00569 - 0.00478 * math.sin(omega_rad))
    obliq = math.radians(23.439291 - 0.0130042 * t_jc + 0.00256 * math.cos(omega_rad))
    decl = math.asin(math.sin(obliq) * math.sin(app_lon))
    ra_rad = math.atan2(math.cos(obliq) * math.sin(app_lon), math.cos(app_lon))
    gmst = (280.46061837 + 360.98564736629 * days_j2000 + 0.000387933 * t_jc**2 - t_jc**3 / 38710000.0) % 360.0
    ha_rad = math.radians(gmst + lon_deg) - ra_rad
    lat_rad = math.radians(lat_deg)
    sin_el = max(-1.0, min(1.0, math.sin(lat_rad) * math.sin(decl) + math.cos(lat_rad) * math.cos(decl) * math.cos(ha_rad)))
    east = -math.cos(decl) * math.sin(ha_rad)
    north = math.sin(decl) * math.cos(lat_rad) - math.cos(decl) * math.sin(lat_rad) * math.cos(ha_rad)
    return SolarPosition(
        azimuth_deg=wrap_deg_360(math.degrees(math.atan2(east, north))),
        elevation_deg=math.degrees(math.asin(sin_el)),
        declination_deg=math.degrees(decl),
    )


def level_body_sun_angles(obs: SunObservation) -> tuple[float, float]:
    """Rotate body-frame sun azimuth/elevation into local level horizon frame."""
    vals = (obs.body_azimuth_deg, obs.body_elevation_deg, obs.roll_deg, obs.pitch_deg, obs.weight)
    if not all(math.isfinite(v) for v in vals) or obs.weight <= 0.0:
        raise ValueError("SunObservation angles must be finite and weight must be positive")
    az, el = math.radians(obs.body_azimuth_deg), math.radians(obs.body_elevation_deg)
    xb, yb, zb = math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el)
    phi, theta = math.radians(obs.roll_deg), math.radians(obs.pitch_deg)
    y1 = yb * math.cos(phi) - zb * math.sin(phi)
    z1 = yb * math.sin(phi) + zb * math.cos(phi)
    xl = xb * math.cos(theta) + z1 * math.sin(theta)
    zl = -xb * math.sin(theta) + z1 * math.cos(theta)
    return wrap_deg_360(math.degrees(math.atan2(y1, xl))), math.degrees(math.asin(max(-1.0, min(1.0, -zl))))


def estimate_sun_heading(
    lat_deg: float, lon_deg: float, utc_dt: datetime, obs: SunObservation, cfg: SunCompassConfig = SunCompassConfig(),
) -> SunHeadingEstimate:
    """Estimate True North heading from ephemeris and observed body sun angles."""
    validate_sun_compass_config(cfg)
    solar = compute_solar_position(lat_deg, lon_deg, utc_dt)
    leveled_az, leveled_el = level_body_sun_angles(obs)
    el_err = leveled_el - solar.elevation_deg
    reason = "ok"
    if solar.elevation_deg < cfg.min_elevation_deg:
        reason = "sun_below_min_elevation"
    elif solar.elevation_deg > cfg.max_elevation_deg:
        reason = "sun_near_zenith"
    elif abs(el_err) > cfg.max_elevation_error_deg:
        reason = "elevation_mismatch"
    valid = reason == "ok"
    conf = 0.0
    if valid:
        zenith_factor = max(0.0, math.cos(math.radians(solar.elevation_deg)))
        res_factor = max(0.0, 1.0 - abs(el_err) / cfg.max_elevation_error_deg)
        conf = max(0.0, min(1.0, zenith_factor * res_factor))
    return SunHeadingEstimate(
        heading_deg=wrap_deg_360(solar.azimuth_deg - leveled_az),
        confidence=conf,
        valid=valid,
        reason=reason,
        solar_azimuth_deg=solar.azimuth_deg,
        solar_elevation_deg=solar.elevation_deg,
        elevation_error_deg=el_err,
    )


@dataclass(frozen=True)
class FusedHeading:
    """Circularly fused True North heading and directional agreement score."""

    heading_deg: float
    confidence: float
    resultant_length: float
    used_count: int


def fuse_sun_headings(
    estimates: Sequence[SunHeadingEstimate], weights: Sequence[float] | None = None,
) -> FusedHeading:
    """Fuse multiple SunHeadingEstimate values via weighted circular mean."""
    if weights is not None and len(weights) != len(estimates):
        raise ValueError("weights length must match estimates length")
    sx = sy = w_sum = c_sum = 0.0
    used = 0
    for idx, est in enumerate(estimates):
        w = 1.0 if weights is None else weights[idx]
        if not math.isfinite(w) or w < 0.0:
            raise ValueError("weights must be finite and non-negative")
        eff_w = w * est.confidence
        if not est.valid or eff_w <= 0.0:
            continue
        rad = math.radians(est.heading_deg)
        sx += eff_w * math.cos(rad)
        sy += eff_w * math.sin(rad)
        w_sum += eff_w
        c_sum += eff_w * est.confidence
        used += 1
    if used == 0 or w_sum <= 0.0:
        raise ValueError("no valid sun heading estimates to fuse")
    r_len = min(1.0, math.hypot(sx, sy) / w_sum)
    if r_len <= 1e-12:
        raise ValueError("ambiguous opposing heading estimates")
    return FusedHeading(
        heading_deg=wrap_deg_360(math.degrees(math.atan2(sy, sx))),
        confidence=max(0.0, min(1.0, (c_sum / w_sum) * r_len)),
        resultant_length=r_len,
        used_count=used,
    )


class SunHeadingTracker:
    """Stateful circular filter tracking True North heading across sun sightings."""

    def __init__(self, alpha: float = 0.35, cfg: SunCompassConfig = SunCompassConfig()) -> None:
        if not (math.isfinite(alpha) and 0.0 < alpha <= 1.0):
            raise ValueError("alpha must be in (0, 1]")
        validate_sun_compass_config(cfg)
        self._alpha = alpha
        self._cfg = cfg
        self._heading_deg: float | None = None

    @property
    def heading_deg(self) -> float | None:
        """Return current smoothed True North heading in degrees, if initialized."""
        return self._heading_deg

    def reset(self) -> None:
        """Clear tracked heading state."""
        self._heading_deg = None

    def update(
        self, lat_deg: float, lon_deg: float, utc_dt: datetime, obs: SunObservation,
    ) -> SunHeadingEstimate:
        """Incorporate a new sun observation and return the smoothed estimate."""
        est = estimate_sun_heading(lat_deg, lon_deg, utc_dt, obs, self._cfg)
        if not est.valid:
            return est
        if self._heading_deg is None:
            self._heading_deg = est.heading_deg
        else:
            err = wrap_deg_180(est.heading_deg - self._heading_deg)
            gain = self._alpha * est.confidence
            self._heading_deg = wrap_deg_360(self._heading_deg + gain * err)
        return SunHeadingEstimate(
            heading_deg=self._heading_deg,
            confidence=est.confidence,
            valid=True,
            reason=est.reason,
            solar_azimuth_deg=est.solar_azimuth_deg,
            solar_elevation_deg=est.solar_elevation_deg,
            elevation_error_deg=est.elevation_error_deg,
        )
