"""WGS84 UTM zone selector and Transverse Mercator projector."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class UtmProjection:
    """Projected UTM coordinate and zone metadata."""

    zone: int
    hemisphere: str
    easting: float
    northing: float
    convergence_rad: float


def validate_lat_lon(lat_deg: float, lon_deg: float) -> None:
    """Validate geodetic latitude and longitude in degrees."""
    if not (math.isfinite(lat_deg) and math.isfinite(lon_deg)):
        raise ValueError("Latitude and longitude must be finite.")
    if not (-80.0 <= lat_deg <= 84.0):
        raise ValueError("Latitude must be within [-80.0, 84.0] degrees for UTM.")
    if not (-180.0 <= lon_deg <= 180.0):
        raise ValueError("Longitude must be within [-180.0, 180.0] degrees.")


def compute_utm_zone(lat_deg: float, lon_deg: float) -> int:
    """Compute the UTM zone number (1..60) including Norway/Svalbard exceptions."""
    raw = int(math.floor((lon_deg + 180.0) / 6.0))
    zone = 60 if raw >= 60 else raw + 1
    if 56.0 <= lat_deg < 64.0 and 3.0 <= lon_deg < 12.0:
        return 32
    if 72.0 <= lat_deg <= 84.0 and 0.0 <= lon_deg < 42.0:
        if lon_deg < 9.0:
            return 31
        if lon_deg < 21.0:
            return 33
        if lon_deg < 33.0:
            return 35
        return 37
    return zone


def project_to_utm(lat_deg: float, lon_deg: float) -> UtmProjection:
    """Project WGS84 geodetic coordinates (degrees) to UTM."""
    validate_lat_lon(lat_deg, lon_deg)
    zone = compute_utm_zone(lat_deg, lon_deg)
    lon0_deg = (zone - 1) * 6.0 - 180.0 + 3.0
    lat, d_lon = math.radians(lat_deg), math.radians(lon_deg - lon0_deg)
    a, f, k0 = 6_378_137.0, 1.0 / 298.257_223_563, 0.9996
    e2 = f * (2.0 - f)
    ep2 = e2 / (1.0 - e2)
    sin_lat, cos_lat, tan_lat = math.sin(lat), math.cos(lat), math.tan(lat)
    n = a / math.sqrt(1.0 - e2 * sin_lat * sin_lat)
    t, c, a_term = tan_lat * tan_lat, ep2 * cos_lat * cos_lat, cos_lat * d_lon
    m = a * (
        (1.0 - e2 / 4.0 - 3.0 * e2 * e2 / 64.0 - 5.0 * e2**3 / 256.0) * lat
        - (3.0 * e2 / 8.0 + 3.0 * e2 * e2 / 32.0 + 45.0 * e2**3 / 1024.0) * math.sin(2.0 * lat)
        + (15.0 * e2 * e2 / 256.0 + 45.0 * e2**3 / 1024.0) * math.sin(4.0 * lat)
        - (35.0 * e2**3 / 3072.0) * math.sin(6.0 * lat)
    )
    easting = 500_000.0 + k0 * n * (
        a_term
        + (1.0 - t + c) * a_term**3 / 6.0
        + (5.0 - 18.0 * t + t * t + 72.0 * c - 58.0 * ep2) * a_term**5 / 120.0
    )
    raw_northing = k0 * (
        m
        + n
        * tan_lat
        * (
            a_term * a_term / 2.0
            + (5.0 - t + 9.0 * c + 4.0 * c * c) * a_term**4 / 24.0
            + (61.0 - 58.0 * t + t * t + 600.0 * c - 330.0 * ep2) * a_term**6 / 720.0
        )
    )
    hemisphere, northing = ("S", raw_northing + 10_000_000.0) if lat_deg < 0.0 else ("N", raw_northing)
    convergence_rad = math.atan(tan_lat * a_term / cos_lat)
    return UtmProjection(zone, hemisphere, easting, northing, convergence_rad)
