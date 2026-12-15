"""Spherical great-circle navigation utilities."""

from __future__ import annotations

from dataclasses import dataclass
import math

EARTH_RADIUS_M: float = 6_371_008.8


@dataclass(frozen=True)
class GeoPoint:
    """Geographic coordinate in decimal degrees."""

    lat_deg: float
    lon_deg: float

    def __post_init__(self) -> None:
        if not math.isfinite(self.lat_deg) or not math.isfinite(self.lon_deg):
            raise ValueError("Latitude and longitude must be finite.")
        if not -90.0 <= self.lat_deg <= 90.0:
            raise ValueError("Latitude must be in [-90, 90].")
        if not -180.0 <= self.lon_deg <= 180.0:
            raise ValueError("Longitude must be in [-180, 180].")


def _validate_radius(radius_m: float) -> float:
    if not math.isfinite(radius_m) or radius_m <= 0.0:
        raise ValueError("Radius must be finite and positive.")
    return radius_m


def haversine_distance_m(
    a: GeoPoint, b: GeoPoint, radius_m: float = EARTH_RADIUS_M
) -> float:
    """Return great-circle Haversine distance in meters between a and b."""
    r = _validate_radius(radius_m)
    lat1, lon1 = math.radians(a.lat_deg), math.radians(a.lon_deg)
    lat2, lon2 = math.radians(b.lat_deg), math.radians(b.lon_deg)
    dlat, dlon = lat2 - lat1, lon2 - lon1
    h = math.sin(dlat * 0.5) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon * 0.5) ** 2
    return 2.0 * r * math.asin(min(1.0, max(0.0, h)) ** 0.5)


def initial_bearing_deg(a: GeoPoint, b: GeoPoint) -> float:
    """Return initial forward bearing in degrees [0, 360) from a to b."""
    lat1, lon1 = math.radians(a.lat_deg), math.radians(a.lon_deg)
    lat2, lon2 = math.radians(b.lat_deg), math.radians(b.lon_deg)
    dlon = lon2 - lon1
    y = math.sin(dlon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def final_bearing_deg(a: GeoPoint, b: GeoPoint) -> float:
    """Return final forward bearing in degrees [0, 360) arriving at b from a."""
    return (initial_bearing_deg(b, a) + 180.0) % 360.0


def destination_point(
    start: GeoPoint,
    bearing_deg: float,
    distance_m: float,
    radius_m: float = EARTH_RADIUS_M,
) -> GeoPoint:
    """Project destination GeoPoint from start along bearing_deg for distance_m."""
    if not math.isfinite(bearing_deg) or not math.isfinite(distance_m):
        raise ValueError("Bearing and distance must be finite.")
    r = _validate_radius(radius_m)
    if distance_m == 0.0:
        return start
    lat1, lon1 = math.radians(start.lat_deg), math.radians(start.lon_deg)
    brng, ang = math.radians(bearing_deg), distance_m / r
    sin_lat2 = min(1.0, max(-1.0, math.sin(lat1) * math.cos(ang) + math.cos(lat1) * math.sin(ang) * math.cos(brng)))
    lat2 = math.asin(sin_lat2)
    lon2 = lon1 + math.atan2(
        math.sin(brng) * math.sin(ang) * math.cos(lat1),
        math.cos(ang) - math.sin(lat1) * math.sin(lat2),
    )
    return GeoPoint(math.degrees(lat2), ((math.degrees(lon2) + 540.0) % 360.0) - 180.0)


def cross_track_distance_m(
    start: GeoPoint,
    end: GeoPoint,
    point: GeoPoint,
    radius_m: float = EARTH_RADIUS_M,
) -> float:
    """Return signed cross-track distance in meters of point from start -> end."""
    r = _validate_radius(radius_m)
    d13 = haversine_distance_m(start, point, r) / r
    theta13 = math.radians(initial_bearing_deg(start, point))
    theta12 = math.radians(initial_bearing_deg(start, end))
    val = min(1.0, max(-1.0, math.sin(d13) * math.sin(theta13 - theta12)))
    return math.asin(val) * r
