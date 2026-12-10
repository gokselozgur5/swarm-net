"""WGS84 geodetic-to-ECEF and local ENU coordinate transformations."""

from dataclasses import dataclass
import math

WGS84_A: float = 6_378_137.0
WGS84_F: float = 1.0 / 298.257_223_563
WGS84_E2: float = WGS84_F * (2.0 - WGS84_F)


@dataclass(frozen=True)
class GeodeticCoord:
    """Geodetic coordinates in degrees and meters above WGS84 ellipsoid."""

    lat_deg: float
    lon_deg: float
    alt_m: float


@dataclass(frozen=True)
class EcefCoord:
    """Earth-Centered, Earth-Fixed (ECEF) coordinates in meters."""

    x_m: float
    y_m: float
    z_m: float


@dataclass(frozen=True)
class EnuCoord:
    """Local East-North-Up (ENU) coordinates in meters."""

    east_m: float
    north_m: float
    up_m: float


def _check_finite3(a: float, b: float, c: float) -> None:
    if not (math.isfinite(a) and math.isfinite(b) and math.isfinite(c)):
        raise ValueError("Coordinate values must be finite.")


def validate_geodetic(coord: GeodeticCoord) -> None:
    """Validate geodetic coordinates for finiteness and lat/lon bounds."""
    _check_finite3(coord.lat_deg, coord.lon_deg, coord.alt_m)
    if not (-90.0 <= coord.lat_deg <= 90.0):
        raise ValueError(f"Latitude out of range [-90, 90]: {coord.lat_deg}")
    if not (-180.0 <= coord.lon_deg <= 180.0):
        raise ValueError(f"Longitude out of range [-180, 180]: {coord.lon_deg}")


def geodetic_to_ecef(coord: GeodeticCoord) -> EcefCoord:
    """Convert WGS84 geodetic coordinates to ECEF coordinates in meters."""
    validate_geodetic(coord)
    lat = math.radians(coord.lat_deg)
    lon = math.radians(coord.lon_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    sin_lon, cos_lon = math.sin(lon), math.cos(lon)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return EcefCoord(
        x_m=(n + coord.alt_m) * cos_lat * cos_lon,
        y_m=(n + coord.alt_m) * cos_lat * sin_lon,
        z_m=(n * (1.0 - WGS84_E2) + coord.alt_m) * sin_lat,
    )


def ecef_to_geodetic(ecef: EcefCoord) -> GeodeticCoord:
    """Convert ECEF coordinates in meters to WGS84 geodetic coordinates."""
    _check_finite3(ecef.x_m, ecef.y_m, ecef.z_m)
    b = WGS84_A * (1.0 - WGS84_F)
    ep2 = (WGS84_A * WGS84_A - b * b) / (b * b)
    p = math.hypot(ecef.x_m, ecef.y_m)
    theta = math.atan2(ecef.z_m * WGS84_A, p * b)
    st, ct = math.sin(theta), math.cos(theta)
    lat = math.atan2(ecef.z_m + ep2 * b * st**3, p - WGS84_E2 * WGS84_A * ct**3)
    lon = math.atan2(ecef.y_m, ecef.x_m)
    sin_lat = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    alt = p / math.cos(lat) - n if abs(math.cos(lat)) > 1e-10 else abs(ecef.z_m) - b
    return GeodeticCoord(math.degrees(lat), math.degrees(lon), alt)


def ecef_to_enu(target: EcefCoord, origin: GeodeticCoord) -> EnuCoord:
    """Convert ECEF target coordinates to local ENU relative to a geodetic origin."""
    _check_finite3(target.x_m, target.y_m, target.z_m)
    orig = geodetic_to_ecef(origin)
    dx, dy, dz = target.x_m - orig.x_m, target.y_m - orig.y_m, target.z_m - orig.z_m
    lat, lon = math.radians(origin.lat_deg), math.radians(origin.lon_deg)
    slat, clat = math.sin(lat), math.cos(lat)
    slon, clon = math.sin(lon), math.cos(lon)
    return EnuCoord(
        east_m=-slon * dx + clon * dy,
        north_m=-slat * clon * dx - slat * slon * dy + clat * dz,
        up_m=clat * clon * dx + clat * slon * dy + slat * dz,
    )


def enu_to_ecef(enu: EnuCoord, origin: GeodeticCoord) -> EcefCoord:
    """Convert local ENU coordinates relative to a geodetic origin back to ECEF."""
    _check_finite3(enu.east_m, enu.north_m, enu.up_m)
    orig = geodetic_to_ecef(origin)
    lat, lon = math.radians(origin.lat_deg), math.radians(origin.lon_deg)
    slat, clat = math.sin(lat), math.cos(lat)
    slon, clon = math.sin(lon), math.cos(lon)
    e, n, u = enu.east_m, enu.north_m, enu.up_m
    return EcefCoord(
        x_m=orig.x_m - slon * e - slat * clon * n + clat * clon * u,
        y_m=orig.y_m + clon * e - slat * slon * n + clat * slon * u,
        z_m=orig.z_m + clat * n + slat * u,
    )
