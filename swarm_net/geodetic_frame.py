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
_MIN_ALT_M = -100_000.0
_MAX_ALT_M = 100_000_000.0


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
        if not (-180.0 <= self.lon_deg <= 180.0):
            raise ValueError("lon_deg must lie within [-180, 180]")
        if not (_MIN_ALT_M <= self.alt_m <= _MAX_ALT_M):
            raise ValueError("alt_m must lie within [-100000, 100000000]")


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
    """Wrap finite longitude in degrees into [-180, 180]."""
    _require_finite(lon_deg, "lon_deg")
    if -180.0 <= lon_deg <= 180.0:
        return lon_deg
    wrapped = ((lon_deg + 180.0) % 360.0) - 180.0
    if wrapped == -180.0 and lon_deg > 0.0:
        return 180.0
    return wrapped


def prime_vertical_radius(lat_rad: float) -> float:
    """Return WGS84 prime vertical radius of curvature N(phi) in meters."""
    _require_finite(lat_rad, "lat_rad")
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


def _origin_trig(origin: LlaPoint) -> tuple[float, float, float, float]:
    lat0 = math.radians(origin.lat_deg)
    lon0 = math.radians(origin.lon_deg)
    return math.sin(lat0), math.cos(lat0), math.sin(lon0), math.cos(lon0)


def ecef_to_enu(point: EcefPoint, origin: LlaPoint) -> EnuVector:
    """Convert an ECEF point into local ENU meters relative to origin."""
    ref = lla_to_ecef(origin)
    dx, dy, dz = point.x_m - ref.x_m, point.y_m - ref.y_m, point.z_m - ref.z_m
    s_lat, c_lat, s_lon, c_lon = _origin_trig(origin)
    return EnuVector(
        east_m=(-s_lon * dx) + (c_lon * dy),
        north_m=(-s_lat * c_lon * dx) - (s_lat * s_lon * dy) + (c_lat * dz),
        up_m=(c_lat * c_lon * dx) + (c_lat * s_lon * dy) + (s_lat * dz),
    )


def enu_to_ecef(enu: EnuVector, origin: LlaPoint) -> EcefPoint:
    """Convert a local ENU vector relative to origin into ECEF meters."""
    ref = lla_to_ecef(origin)
    s_lat, c_lat, s_lon, c_lon = _origin_trig(origin)
    e, n, u = enu.east_m, enu.north_m, enu.up_m
    return EcefPoint(
        x_m=ref.x_m + (-s_lon * e) - (s_lat * c_lon * n) + (c_lat * c_lon * u),
        y_m=ref.y_m + (c_lon * e) - (s_lat * s_lon * n) + (c_lat * s_lon * u),
        z_m=ref.z_m + (c_lat * n) + (s_lat * u),
    )


def lla_to_enu(point: LlaPoint, origin: LlaPoint) -> EnuVector:
    """Convert geodetic LLA directly into local ENU meters relative to origin."""
    return ecef_to_enu(lla_to_ecef(point), origin)


def enu_to_lla(enu: EnuVector, origin: LlaPoint) -> LlaPoint:
    """Convert local ENU meters relative to origin back into WGS84 LLA."""
    return ecef_to_lla(enu_to_ecef(enu, origin))


def great_circle_distance_m(
    a: LlaPoint, b: LlaPoint, radius_m: float = WGS84_MEAN_RADIUS_M
) -> float:
    """Return Haversine surface great-circle distance in meters."""
    if not math.isfinite(radius_m) or radius_m <= 0.0:
        raise ValueError("radius_m must be positive and finite")
    lat1, lon1 = math.radians(a.lat_deg), math.radians(a.lon_deg)
    lat2, lon2 = math.radians(b.lat_deg), math.radians(b.lon_deg)
    d_lat, d_lon = lat2 - lat1, lon2 - lon1
    sin_dlat = math.sin(0.5 * d_lat)
    sin_dlon = math.sin(0.5 * d_lon)
    h = sin_dlat * sin_dlat + math.cos(lat1) * math.cos(lat2) * sin_dlon * sin_dlon
    return 2.0 * radius_m * math.asin(min(1.0, math.sqrt(h)))


def ecef_chord_distance_m(a: LlaPoint, b: LlaPoint) -> float:
    """Return 3D straight-line Euclidean chord distance in ECEF meters."""
    pa, pb = lla_to_ecef(a), lla_to_ecef(b)
    return math.hypot(pb.x_m - pa.x_m, pb.y_m - pa.y_m, pb.z_m - pa.z_m)


@dataclass(frozen=True)
class GeodeticFrame:
    """Anchored local ENU frame converter backed by a WGS84 LLA origin."""

    origin: LlaPoint

    def to_enu(self, point: LlaPoint) -> EnuVector:
        """Convert LLA point into local ENU meters relative to this origin."""
        return lla_to_enu(point, self.origin)

    def to_lla(self, enu: EnuVector) -> LlaPoint:
        """Convert local ENU meters into WGS84 LLA using this origin."""
        return enu_to_lla(enu, self.origin)

    def to_vec3(self, point: LlaPoint) -> Vec3:
        """Convert LLA point directly into a local ENU SwarmNet Vec3."""
        return self.to_enu(point).to_vec3()

    def vec3_to_lla(self, vec: Vec3) -> LlaPoint:
        """Convert a local ENU SwarmNet Vec3 back into WGS84 LLA."""
        return self.to_lla(EnuVector.from_vec3(vec))
