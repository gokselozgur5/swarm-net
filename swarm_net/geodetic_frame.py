"""WGS84 geodetic LLA, ECEF, and local ENU coordinate frame conversions."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .models import Vec3

WGS84_A_M = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_B_M = WGS84_A_M * (1.0 - WGS84_F)
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
WGS84_EP2 = (WGS84_A_M**2 - WGS84_B_M**2) / (WGS84_B_M**2)
WGS84_MEAN_RADIUS_M = 6371008.8


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


@dataclass(frozen=True)
class LlaPoint:
    """WGS84 geodetic coordinate in degrees and meters above ellipsoid."""

    lat_deg: float
    lon_deg: float
    alt_m: float = 0.0

    def __post_init__(self) -> None:
        _require_finite(self.lat_deg, "lat_deg")
        _require_finite(self.lon_deg, "lon_deg")
        _require_finite(self.alt_m, "alt_m")
        if not (-90.0 <= self.lat_deg <= 90.0):
            raise ValueError("lat_deg must lie within [-90, 90]")


@dataclass(frozen=True)
class EcefPoint:
    """Earth-Centered Earth-Fixed Cartesian coordinate in meters."""

    x_m: float
    y_m: float
    z_m: float

    def __post_init__(self) -> None:
        _require_finite(self.x_m, "x_m")
        _require_finite(self.y_m, "y_m")
        _require_finite(self.z_m, "z_m")


@dataclass(frozen=True)
class EnuVector:
    """Local East-North-Up tangent-plane vector in meters."""

    east_m: float
    north_m: float
    up_m: float

    def __post_init__(self) -> None:
        _require_finite(self.east_m, "east_m")
        _require_finite(self.north_m, "north_m")
        _require_finite(self.up_m, "up_m")

    def to_vec3(self) -> Vec3:
        """Convert this ENU vector into a SwarmNet Vec3 (x=E, y=N, z=U)."""
        return Vec3(self.east_m, self.north_m, self.up_m)

    @classmethod
    def from_vec3(cls, vec: Vec3) -> EnuVector:
        """Create an EnuVector from a SwarmNet Vec3 (x=E, y=N, z=U)."""
        return cls(vec.x, vec.y, vec.z)


def wrap_lon_deg(lon_deg: float) -> float:
    """Wrap finite longitude in degrees into [-180, 180)."""
    _require_finite(lon_deg, "lon_deg")
    return ((lon_deg + 180.0) % 360.0) - 180.0


def prime_vertical_radius(lat_rad: float) -> float:
    """Return WGS84 prime vertical radius of curvature N(phi) in meters."""
    sin_lat = math.sin(lat_rad)
    return WGS84_A_M / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)


def lla_to_ecef(lla: LlaPoint) -> EcefPoint:
    """Convert WGS84 geodetic LLA coordinates to ECEF meters."""
    lat = math.radians(lla.lat_deg)
    lon = math.radians(lla.lon_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    n = prime_vertical_radius(lat)
    r_xy = (n + lla.alt_m) * cos_lat
    return EcefPoint(
        x_m=r_xy * math.cos(lon),
        y_m=r_xy * math.sin(lon),
        z_m=(n * (1.0 - WGS84_E2) + lla.alt_m) * sin_lat,
    )


def ecef_to_lla(
    ecef: EcefPoint, max_iters: int = 8, tol_rad: float = 1e-13
) -> LlaPoint:
    """Convert ECEF meters to WGS84 LLA via Bowring seed and iterative polish."""
    p = math.hypot(ecef.x_m, ecef.y_m)
    if p < 1e-12:
        lat_deg = 90.0 if ecef.z_m >= 0.0 else -90.0
        return LlaPoint(lat_deg=lat_deg, lon_deg=0.0, alt_m=abs(ecef.z_m) - WGS84_B_M)

    theta = math.atan2(ecef.z_m * WGS84_A_M, p * WGS84_B_M)
    sin_t, cos_t = math.sin(theta), math.cos(theta)
    lat = math.atan2(
        ecef.z_m + WGS84_EP2 * WGS84_B_M * (sin_t**3),
        p - WGS84_E2 * WGS84_A_M * (cos_t**3),
    )
    for _ in range(max_iters):
        n = prime_vertical_radius(lat)
        lat_next = math.atan2(ecef.z_m + WGS84_E2 * n * math.sin(lat), p)
        if abs(lat_next - lat) <= tol_rad:
            lat = lat_next
            break
        lat = lat_next

    n = prime_vertical_radius(lat)
    alt = p * math.cos(lat) + ecef.z_m * math.sin(lat) - (WGS84_A_M**2) / n
    lon_deg = wrap_lon_deg(math.degrees(math.atan2(ecef.y_m, ecef.x_m)))
    return LlaPoint(lat_deg=math.degrees(lat), lon_deg=lon_deg, alt_m=alt)
