"""Ballistic parachute emergency descent and 2-sigma footprint predictor."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from swarm_net.models import Vec3


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_bound(value: float, name: str, positive: bool = False) -> None:
    _require_finite(value, name)
    if positive and value <= 0.0:
        raise ValueError(f"{name} must be positive")
    if not positive and value < 0.0:
        raise ValueError(f"{name} must be non-negative")


@dataclass(frozen=True)
class ParachuteConfig:
    """Physical and uncertainty parameters for ballistic parachute recovery."""

    mass_kg: float = 4.5
    canopy_area_m2: float = 2.5
    drag_coefficient: float = 1.35
    air_density_kg_m3: float = 1.225
    opening_delay_s: float = 1.0
    deployment_drag_factor: float = 0.5
    gravity_mps2: float = 9.80665
    wind_sigma_mps: float = 1.5
    position_sigma_m: float = 2.0
    delay_sigma_s: float = 0.25
    sink_sigma_fraction: float = 0.08

    def __post_init__(self) -> None:
        for a in ("mass_kg", "canopy_area_m2", "drag_coefficient", "air_density_kg_m3", "gravity_mps2"):
            _require_bound(getattr(self, a), a, positive=True)
        for a in ("opening_delay_s", "wind_sigma_mps", "position_sigma_m", "delay_sigma_s", "sink_sigma_fraction"):
            _require_bound(getattr(self, a), a, positive=False)
        if not math.isfinite(self.deployment_drag_factor) or not (0.0 <= self.deployment_drag_factor <= 1.0):
            raise ValueError("deployment_drag_factor must be in [0, 1]")



def _validate_vec3(vec: Vec3, name: str) -> None:
    _require_finite(vec.x, f"{name}.x")
    _require_finite(vec.y, f"{name}.y")
    _require_finite(vec.z, f"{name}.z")


@dataclass(frozen=True)
class WindLayer:
    """Horizontal wind velocity across an AGL altitude band in ENU meters."""

    min_alt_agl_m: float
    max_alt_agl_m: float
    wind_x_mps: float
    wind_y_mps: float

    def __post_init__(self) -> None:
        _require_bound(self.min_alt_agl_m, "min_alt_agl_m", positive=False)
        if not math.isfinite(self.max_alt_agl_m) or self.max_alt_agl_m <= self.min_alt_agl_m:
            raise ValueError("max_alt_agl_m must exceed min_alt_agl_m")
        _require_finite(self.wind_x_mps, "wind_x_mps")
        _require_finite(self.wind_y_mps, "wind_y_mps")


@dataclass(frozen=True)
class ReleaseState:
    """UAV position and velocity in ENU frame when parachute deploys."""

    position: Vec3
    velocity: Vec3
    ground_elevation_m: float = 0.0

    def __post_init__(self) -> None:
        _validate_vec3(self.position, "position")
        _validate_vec3(self.velocity, "velocity")
        _require_finite(self.ground_elevation_m, "ground_elevation_m")
        if self.position.z <= self.ground_elevation_m:
            raise ValueError("release altitude must exceed ground_elevation_m")


@dataclass(frozen=True)
class DescentPrediction:
    """Ballistic opening and canopy-steady vertical descent summary."""

    opening_duration_s: float
    opening_altitude_agl_m: float
    canopy_descent_time_s: float
    total_descent_time_s: float
    terminal_sink_mps: float
    impact_vertical_speed_mps: float
    impact_kinetic_energy_j: float
    deployed_below_ground: bool


def compute_terminal_sink_speed(cfg: ParachuteConfig) -> float:
    """Return steady-state canopy vertical sink speed in m/s."""
    denom = cfg.air_density_kg_m3 * cfg.canopy_area_m2 * cfg.drag_coefficient
    return math.sqrt((2.0 * cfg.mass_kg * cfg.gravity_mps2) / denom)


def compute_descent_profile(release: ReleaseState, cfg: ParachuteConfig = ParachuteConfig()) -> DescentPrediction:
    """Predict ballistic opening transient, canopy descent time, and impact speed."""
    agl = release.position.z - release.ground_elevation_m
    vz0 = release.velocity.z
    g = cfg.gravity_mps2
    terminal_sink = compute_terminal_sink_speed(cfg)
    t_ballistic = (vz0 + math.sqrt(vz0 * vz0 + 2.0 * g * agl)) / g
    if t_ballistic <= cfg.opening_delay_s:
        impact_vz = abs(vz0 - g * t_ballistic)
        ke = 0.5 * cfg.mass_kg * impact_vz * impact_vz
        return DescentPrediction(t_ballistic, 0.0, 0.0, t_ballistic, terminal_sink, impact_vz, ke, True)
    t_open = cfg.opening_delay_s
    h_open = agl + vz0 * t_open - 0.5 * g * t_open * t_open
    canopy_time = h_open / terminal_sink
    ke = 0.5 * cfg.mass_kg * terminal_sink * terminal_sink
    return DescentPrediction(t_open, h_open, canopy_time, t_open + canopy_time, terminal_sink, terminal_sink, ke, False)


def compute_ballistic_drift(
    release: ReleaseState, descent: DescentPrediction, cfg: ParachuteConfig
) -> tuple[float, float]:
    """Return horizontal inertial drift (dx, dy) during parachute deployment."""
    _require_finite(descent.opening_duration_s, "opening_duration_s")
    factor = descent.opening_duration_s * cfg.deployment_drag_factor
    return (release.velocity.x * factor, release.velocity.y * factor)


def compute_wind_drift(
    opening_altitude_agl_m: float,
    terminal_sink_mps: float,
    default_wind: tuple[float, float] = (0.0, 0.0),
    wind_layers: Sequence[WindLayer] = (),
) -> tuple[float, float]:
    """Integrate canopy wind drift (dx, dy) from opening AGL altitude to ground."""
    _require_bound(opening_altitude_agl_m, "opening_altitude_agl_m", positive=False)
    _require_bound(terminal_sink_mps, "terminal_sink_mps", positive=True)
    _require_finite(default_wind[0], "default_wind[0]")
    _require_finite(default_wind[1], "default_wind[1]")
    if opening_altitude_agl_m == 0.0:
        return (0.0, 0.0)
    ordered = sorted(wind_layers, key=lambda layer: layer.min_alt_agl_m)
    for prev, curr in zip(ordered, ordered[1:]):
        if curr.min_alt_agl_m < prev.max_alt_agl_m:
            raise ValueError("wind_layers must not overlap")
    drift_x, drift_y, covered_h = 0.0, 0.0, 0.0
    for layer in ordered:
        overlap = min(layer.max_alt_agl_m, opening_altitude_agl_m) - max(layer.min_alt_agl_m, 0.0)
        if overlap > 0.0:
            dt = overlap / terminal_sink_mps
            drift_x += layer.wind_x_mps * dt
            drift_y += layer.wind_y_mps * dt
            covered_h += overlap
    uncovered_h = max(0.0, opening_altitude_agl_m - covered_h)
    if uncovered_h > 0.0:
        dt = uncovered_h / terminal_sink_mps
        drift_x += default_wind[0] * dt
        drift_y += default_wind[1] * dt
    return (drift_x, drift_y)


@dataclass(frozen=True)
class DispersionEllipse:
    """2-sigma horizontal landing dispersion ellipse in ENU coordinates."""

    center_x_m: float
    center_y_m: float
    semi_major_m: float
    semi_minor_m: float
    orientation_rad: float
    sigma_scale: float = 2.0

    @property
    def area_m2(self) -> float:
        """Return ellipse footprint area in square meters."""
        _require_finite(self.semi_major_m, "semi_major_m")
        _require_finite(self.semi_minor_m, "semi_minor_m")
        return math.pi * self.semi_major_m * self.semi_minor_m

    def contains_point(self, x_m: float, y_m: float) -> bool:
        """Return True if (x_m, y_m) lies inside or on the ellipse boundary."""
        _require_finite(self.orientation_rad, "orientation_rad")
        _require_finite(self.center_x_m, "center_x_m")
        _require_finite(self.center_y_m, "center_y_m")
        _require_finite(x_m, "x_m")
        _require_finite(y_m, "y_m")
        dx = x_m - self.center_x_m
        dy = y_m - self.center_y_m
        cos_a, sin_a = math.cos(self.orientation_rad), math.sin(self.orientation_rad)
        local_x = dx * cos_a + dy * sin_a
        local_y = -dx * sin_a + dy * cos_a
        _require_finite(self.semi_major_m, "semi_major_m")
        if self.semi_major_m < 1e-9:
            raise ValueError("semi_major_m must be at least 1e-9")
        a = max(self.semi_major_m, 1e-9)
        _require_finite(self.semi_minor_m, "semi_minor_m")
        if self.semi_minor_m < 1e-9:
            raise ValueError("semi_minor_m must be at least 1e-9")
        b = max(self.semi_minor_m, 1e-9)
        return (local_x / a) ** 2 + (local_y / b) ** 2 <= 1.0 + 1e-12

    def sample_boundary(self, num_points: int = 32) -> tuple[tuple[float, float], ...]:
        """Return evenly spaced ENU perimeter points around the ellipse."""
        if num_points < 8:
            raise ValueError("num_points must be at least 8")
        _require_finite(self.orientation_rad, "orientation_rad")
        _require_finite(self.semi_major_m, "semi_major_m")
        _require_finite(self.semi_minor_m, "semi_minor_m")
        _require_finite(self.center_x_m, "center_x_m")
        _require_finite(self.center_y_m, "center_y_m")
        cos_a, sin_a = math.cos(self.orientation_rad), math.sin(self.orientation_rad)
        pts: list[tuple[float, float]] = []
        for idx in range(num_points):
            theta = (2.0 * math.pi * idx) / num_points
            lx = self.semi_major_m * math.cos(theta)
            ly = self.semi_minor_m * math.sin(theta)
            pts.append((self.center_x_m + lx * cos_a - ly * sin_a, self.center_y_m + lx * sin_a + ly * cos_a))
        return tuple(pts)


def compute_dispersion_ellipse(
    center_xy: tuple[float, float],
    release: ReleaseState,
    descent: DescentPrediction,
    wind_drift: tuple[float, float],
    cfg: ParachuteConfig = ParachuteConfig(),
    sigma_scale: float = 2.0,
) -> DispersionEllipse:
    """Compute sigma-scaled horizontal dispersion ellipse from covariance propagation."""
    _require_finite(center_xy[0], "center_x_m")
    _require_finite(center_xy[1], "center_y_m")
    _require_bound(sigma_scale, "sigma_scale", positive=True)
    sx = release.velocity.x * cfg.deployment_drag_factor * cfg.delay_sigma_s
    sy = release.velocity.y * cfg.deployment_drag_factor * cfg.delay_sigma_s
    _require_finite(wind_drift[0], "wind_drift_x")
    _require_finite(wind_drift[1], "wind_drift_y")
    _require_finite(descent.total_descent_time_s, "total_descent_time_s")
    var_iso = cfg.position_sigma_m ** 2 + (cfg.wind_sigma_mps * descent.total_descent_time_s) ** 2
    wx = wind_drift[0] * cfg.sink_sigma_fraction
    wy = wind_drift[1] * cfg.sink_sigma_fraction
    cxx = var_iso + sx * sx + wx * wx
    cyy = var_iso + sy * sy + wy * wy
    cxy = sx * sy + wx * wy
    diff = cxx - cyy
    disc = math.hypot(diff, 2.0 * cxy)
    if 0.0 < disc <= 1e-12:
        raise ValueError("dispersion discriminant must exceed 1e-12")
    lam1 = max(0.0, 0.5 * (cxx + cyy + disc))
    lam2 = max(0.0, 0.5 * (cxx + cyy - disc))
    angle = 0.5 * math.atan2(2.0 * cxy, diff) if disc > 1e-12 else 0.0
    return DispersionEllipse(
        center_x_m=center_xy[0],
        center_y_m=center_xy[1],
        semi_major_m=sigma_scale * math.sqrt(lam1),
        semi_minor_m=sigma_scale * math.sqrt(lam2),
        orientation_rad=angle,
        sigma_scale=sigma_scale,
    )


@dataclass(frozen=True)
class LandingPrediction:
    """Combined vertical descent, wind-drifted landing center, and dispersion footprint."""

    landing_center: Vec3
    descent: DescentPrediction
    dispersion: DispersionEllipse
    ballistic_drift_m: tuple[float, float]
    wind_drift_m: tuple[float, float]


def predict_parabolic_landing(
    release: ReleaseState,
    default_wind: tuple[float, float] = (0.0, 0.0),
    wind_layers: Sequence[WindLayer] = (),
    cfg: ParachuteConfig = ParachuteConfig(),
    sigma_scale: float = 2.0,
) -> LandingPrediction:
    """Predict emergency parachute landing center, descent profile, and 2-sigma ellipse."""
    descent = compute_descent_profile(release, cfg)
    ballistic_dx, ballistic_dy = compute_ballistic_drift(release, descent, cfg)
    wind_dx, wind_dy = compute_wind_drift(
        descent.opening_altitude_agl_m, descent.terminal_sink_mps, default_wind, wind_layers
    )
    cx = release.position.x + ballistic_dx + wind_dx
    cy = release.position.y + ballistic_dy + wind_dy
    dispersion = compute_dispersion_ellipse((cx, cy), release, descent, (wind_dx, wind_dy), cfg, sigma_scale)
    center = Vec3(cx, cy, release.ground_elevation_m)
    return LandingPrediction(center, descent, dispersion, (ballistic_dx, ballistic_dy), (wind_dx, wind_dy))


def _validate_circle(zone_id: str, cx: float, cy: float, radius_m: float) -> None:
    if not zone_id:
        raise ValueError("zone_id must be non-empty")
    _require_finite(cx, "center_x_m")
    _require_finite(cy, "center_y_m")
    _require_bound(radius_m, "radius_m", positive=True)


@dataclass(frozen=True)
class SafeCircleZone:
    """Circular approved emergency landing zone in ENU meters."""

    zone_id: str
    center_x_m: float
    center_y_m: float
    radius_m: float

    def __post_init__(self) -> None:
        _validate_circle(self.zone_id, self.center_x_m, self.center_y_m, self.radius_m)

    def signed_clearance(self, x_m: float, y_m: float) -> float:
        """Return signed inward margin in meters (>= 0 inside zone)."""
        _require_finite(x_m, "x_m")
        _require_finite(y_m, "y_m")
        return self.radius_m - math.hypot(x_m - self.center_x_m, y_m - self.center_y_m)


@dataclass(frozen=True)
class HazardCircleZone:
    """Circular ground hazard exclusion zone in ENU meters."""

    zone_id: str
    center_x_m: float
    center_y_m: float
    radius_m: float

    def __post_init__(self) -> None:
        _validate_circle(self.zone_id, self.center_x_m, self.center_y_m, self.radius_m)

    def clearance_from(self, x_m: float, y_m: float) -> float:
        """Return signed outward clearance in meters (>= 0 outside hazard)."""
        _require_finite(x_m, "x_m")
        _require_finite(y_m, "y_m")
        return math.hypot(x_m - self.center_x_m, y_m - self.center_y_m) - self.radius_m


def _point_to_segment_distance(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    _require_finite(px, "px")
    _require_finite(py, "py")
    _require_finite(ax, "ax")
    _require_finite(ay, "ay")
    _require_finite(bx, "bx")
    _require_finite(by, "by")
    dx, dy = bx - ax, by - ay
    len_sq = dx * dx + dy * dy
    if len_sq <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / len_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


@dataclass(frozen=True)
class SafePolygonZone:
    """Polygonal approved emergency landing zone in ENU meters."""

    zone_id: str
    vertices: tuple[tuple[float, float], ...]

    def __post_init__(self) -> None:
        if not self.zone_id or len(self.vertices) < 3:
            raise ValueError("zone_id must be non-empty and polygon requires at least 3 vertices")
        for idx, (vx, vy) in enumerate(self.vertices):
            _require_finite(vx, f"vertices[{idx}][0]")
            _require_finite(vy, f"vertices[{idx}][1]")

    def _contains(self, x_m: float, y_m: float) -> bool:
        inside = False
        n = len(self.vertices)
        for i in range(n):
            x1, y1 = self.vertices[i]
            x2, y2 = self.vertices[(i + 1) % n]
            if (y1 > y_m) != (y2 > y_m) and x_m < (x2 - x1) * (y_m - y1) / (y2 - y1) + x1:
                inside = not inside
        return inside

    def signed_clearance(self, x_m: float, y_m: float) -> float:
        """Return signed inward margin in meters (>= 0 inside polygon)."""
        _require_finite(x_m, "x_m")
        _require_finite(y_m, "y_m")
        n = len(self.vertices)
        min_dist = min(
            _point_to_segment_distance(x_m, y_m, *self.vertices[i], *self.vertices[(i + 1) % n])
            for i in range(n)
        )
        return min_dist if (min_dist <= 1e-9 or self._contains(x_m, y_m)) else -min_dist


@dataclass(frozen=True)
class SafeZoneAssessment:
    """Result of evaluating predicted 2-sigma footprint against safe and hazard zones."""

    is_safe: bool
    center_inside_safe_zone: bool
    ellipse_fully_contained: bool
    hazard_overlap: bool
    matched_safe_zone_id: str | None
    min_boundary_clearance_m: float
    reason: str


def _point_to_ellipse_distance(ellipse: DispersionEllipse, px: float, py: float) -> float:
    _require_finite(px, "px")
    _require_finite(py, "py")
    _require_finite(ellipse.orientation_rad, "orientation_rad")
    _require_finite(ellipse.semi_major_m, "semi_major_m")
    if ellipse.semi_major_m < 1e-9:
        raise ValueError("semi_major_m must be at least 1e-9")
    _require_finite(ellipse.semi_minor_m, "semi_minor_m")
    if ellipse.semi_minor_m < 1e-9:
        raise ValueError("semi_minor_m must be at least 1e-9")
    _require_finite(ellipse.center_x_m, "center_x_m")
    _require_finite(ellipse.center_y_m, "center_y_m")
    a, b = max(ellipse.semi_major_m, 1e-9), max(ellipse.semi_minor_m, 1e-9)
    cos_a, sin_a = math.cos(ellipse.orientation_rad), math.sin(ellipse.orientation_rad)
    dx, dy = px - ellipse.center_x_m, py - ellipse.center_y_m
    u, v = abs(dx * cos_a + dy * sin_a), abs(-dx * sin_a + dy * cos_a)
    if (u / a) ** 2 + (v / b) ** 2 <= 1.0:
        return 0.0
    a2, b2 = a * a, b * b
    lo, hi = 0.0, math.hypot(a * u, b * v)
    for _ in range(56):
        mid = 0.5 * (lo + hi)
        val = (a * u / (mid + a2)) ** 2 + (b * v / (mid + b2)) ** 2
        if val > 1.0:
            lo = mid
        else:
            hi = mid
    t = 0.5 * (lo + hi)
    return math.hypot(u - a2 * u / (t + a2), v - b2 * v / (t + b2))


def _polygon_enters_ellipse(ellipse: DispersionEllipse, vertices: tuple[tuple[float, float], ...]) -> bool:
    _require_finite(ellipse.orientation_rad, "orientation_rad")
    _require_finite(ellipse.semi_major_m, "semi_major_m")
    if ellipse.semi_major_m < 1e-9:
        raise ValueError("semi_major_m must be at least 1e-9")
    _require_finite(ellipse.semi_minor_m, "semi_minor_m")
    if ellipse.semi_minor_m < 1e-9:
        raise ValueError("semi_minor_m must be at least 1e-9")
    _require_finite(ellipse.center_x_m, "center_x_m")
    _require_finite(ellipse.center_y_m, "center_y_m")
    a, b = max(ellipse.semi_major_m, 1e-9), max(ellipse.semi_minor_m, 1e-9)
    cos_a, sin_a = math.cos(ellipse.orientation_rad), math.sin(ellipse.orientation_rad)
    unit = [(((vx - ellipse.center_x_m) * cos_a + (vy - ellipse.center_y_m) * sin_a) / a,
             (-(vx - ellipse.center_x_m) * sin_a + (vy - ellipse.center_y_m) * cos_a) / b) for vx, vy in vertices]
    return any(_point_to_segment_distance(0.0, 0.0, *unit[i], *unit[(i + 1) % len(unit)]) < 1.0 - 1e-9 for i in range(len(unit)))


def evaluate_landing_safety(
    prediction: LandingPrediction,
    safe_zones: Sequence[SafeCircleZone | SafePolygonZone],
    hazard_zones: Sequence[HazardCircleZone] = (),
    boundary_samples: int = 64,
) -> SafeZoneAssessment:
    """Check whether landing center and 2-sigma ellipse stay inside safe zones and clear of hazards."""
    cx, cy = prediction.landing_center.x, prediction.landing_center.y
    pts = prediction.dispersion.sample_boundary(boundary_samples) + ((cx, cy),)
    min_hz = min(
        (_point_to_ellipse_distance(prediction.dispersion, hz.center_x_m, hz.center_y_m) - hz.radius_m for hz in hazard_zones),
        default=float("inf"),
    )
    hazard_overlap = min_hz < 0.0
    if not safe_zones:
        return SafeZoneAssessment(False, False, False, hazard_overlap, None, min_hz if hazard_zones else float("-inf"), "no_safe_zones")
    def _zone_clr(z: SafeCircleZone | SafePolygonZone) -> float:
        clr = min(z.signed_clearance(px, py) for px, py in pts)
        return min(clr, -1e-6) if isinstance(z, SafePolygonZone) and _polygon_enters_ellipse(prediction.dispersion, z.vertices) else clr
    best_zone = max(safe_zones, key=_zone_clr)
    best_fp_clr = _zone_clr(best_zone)
    center_ok = any(z.signed_clearance(cx, cy) >= 0.0 for z in safe_zones)
    ellipse_ok = best_fp_clr >= 0.0
    clearance = min(best_fp_clr, min_hz) if hazard_zones else best_fp_clr
    is_safe = ellipse_ok and not hazard_overlap
    reason = (
        "safe" if is_safe
        else "hazard_overlap" if hazard_overlap
        else "footprint_exceeds_safe_zone" if center_ok
        else "center_outside_safe_zone"
    )
    matched_id = best_zone.zone_id if (center_ok or ellipse_ok) else None
    return SafeZoneAssessment(is_safe, center_ok, ellipse_ok, hazard_overlap, matched_id, clearance, reason)
