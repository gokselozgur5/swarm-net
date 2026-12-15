"""Wake vortex and rotor wash separation guard with velocity decay advisory."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class WakeSeverity(str, Enum):
    """Wake vortex and rotor wash encounter severity levels."""

    NOMINAL = "nominal"
    ADVISORY = "advisory"
    WARNING = "warning"
    CRITICAL = "critical"


class WakeAdvisoryAction(str, Enum):
    """Separation action recommended by the wake turbulence guard."""

    CLEAR = "clear"
    OFFSET_LATERAL = "offset_lateral"
    CLIMB_ABOVE_WAKE = "climb_above_wake"
    HOLD_SEPARATION = "hold_separation"


@dataclass(frozen=True)
class WakeTurbulenceConfig:
    """Validated thresholds for wake cone geometry and tangential decay."""

    air_density_kg_m3: float = 1.225
    cone_half_angle_deg: float = 12.0
    max_wake_distance_m: float = 120.0
    hover_speed_threshold_mps: float = 1.5
    vortex_core_radius_m: float = 0.35
    core_growth_rate: float = 0.015
    eddy_decay_rate_per_s: float = 0.12
    downwash_sink_mps: float = 1.2
    safe_tangential_mps: float = 2.0
    warn_tangential_mps: float = 4.0
    critical_tangential_mps: float = 6.5
    min_lateral_margin_m: float = 2.5
    min_vertical_margin_m: float = 2.0
    hold_confirm_steps: int = 2


def validate_wake_turbulence_config(cfg: WakeTurbulenceConfig) -> None:
    """Validate aerodynamic density, cone angle, core, and velocity thresholds."""
    vals = (
        cfg.air_density_kg_m3, cfg.cone_half_angle_deg, cfg.max_wake_distance_m,
        cfg.hover_speed_threshold_mps, cfg.vortex_core_radius_m, cfg.core_growth_rate,
        cfg.eddy_decay_rate_per_s, cfg.downwash_sink_mps, cfg.safe_tangential_mps,
        cfg.warn_tangential_mps, cfg.critical_tangential_mps,
        cfg.min_lateral_margin_m, cfg.min_vertical_margin_m,
    )
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("all numeric configuration values must be finite")
    if cfg.air_density_kg_m3 <= 0.0 or not (0.0 < cfg.cone_half_angle_deg < 60.0):
        raise ValueError("air_density_kg_m3 > 0 and cone_half_angle_deg in (0, 60) required")
    if cfg.max_wake_distance_m <= 0.0 or cfg.hover_speed_threshold_mps <= 0.0:
        raise ValueError("max_wake_distance_m and hover_speed_threshold_mps must be > 0")
    if cfg.vortex_core_radius_m <= 0.0 or cfg.core_growth_rate < 0.0 or cfg.eddy_decay_rate_per_s < 0.0:
        raise ValueError("core radius must be > 0 with non-negative growth and decay")
    if not (0.0 < cfg.safe_tangential_mps < cfg.warn_tangential_mps < cfg.critical_tangential_mps):
        raise ValueError("tangential thresholds must satisfy 0 < safe < warn < critical")
    if cfg.downwash_sink_mps < 0.0 or cfg.min_lateral_margin_m <= 0.0 or cfg.min_vertical_margin_m <= 0.0:
        raise ValueError("margins must be > 0 and downwash_sink_mps >= 0")
    if cfg.hold_confirm_steps < 1:
        raise ValueError("hold_confirm_steps must be >= 1")


@dataclass(frozen=True)
class WakeSourceState:
    """Kinematic and aerodynamic state of a wake-generating aircraft."""

    source_id: str
    position_m: tuple[float, float, float]
    velocity_mps: tuple[float, float, float]
    mass_kg: float
    wingspan_or_rotor_m: float


@dataclass(frozen=True)
class FollowerState:
    """Kinematic state of a trailing or neighboring aircraft."""

    follower_id: str
    position_m: tuple[float, float, float]
    velocity_mps: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class WakeConeGeometry:
    """Downstream wake or rotor wash cone geometry relative to a leader."""

    is_hover_wash: bool
    downstream_m: float
    lateral_offset_m: float
    vertical_offset_m: float
    radial_offset_m: float
    cone_radius_m: float
    wake_age_s: float
    inside_cone: bool


def _validate_vec3(vec: tuple[float, float, float], label: str) -> None:
    if len(vec) != 3 or not all(math.isfinite(c) for c in vec):
        raise ValueError(f"{label} must be 3 finite numbers")


def _validate_source_aerodynamics(source: WakeSourceState) -> None:
    if not (math.isfinite(source.mass_kg) and source.mass_kg > 0.0):
        raise ValueError("source.mass_kg must be finite and > 0")
    if not (math.isfinite(source.wingspan_or_rotor_m) and source.wingspan_or_rotor_m > 0.0):
        raise ValueError("source.wingspan_or_rotor_m must be finite and > 0")


def _validate_states(source: WakeSourceState, follower: FollowerState) -> None:
    _validate_vec3(source.position_m, "source.position_m")
    _validate_vec3(source.velocity_mps, "source.velocity_mps")
    _validate_vec3(follower.position_m, "follower.position_m")
    _validate_vec3(follower.velocity_mps, "follower.velocity_mps")
    _validate_source_aerodynamics(source)


def compute_wake_cone_geometry(
    source: WakeSourceState,
    follower: FollowerState,
    cfg: WakeTurbulenceConfig = WakeTurbulenceConfig(),
) -> WakeConeGeometry:
    """Compute follower position relative to leader wake or rotor wash cone."""
    validate_wake_turbulence_config(cfg)
    _validate_states(source, follower)
    dx, dy, dz = (follower.position_m[i] - source.position_m[i] for i in range(3))
    vx, vy, vz = source.velocity_mps
    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
    is_hover = speed < cfg.hover_speed_threshold_mps
    if is_hover:
        downstream_m, lateral_m, vert_m = -dz, math.hypot(dx, dy), dz
        radial_m = lateral_m
        if cfg.downwash_sink_mps < 0.5:
            raise ValueError("downwash_sink_mps must be at least 0.5")
        age_s = max(0.0, downstream_m) / max(cfg.downwash_sink_mps, 0.5)
    else:
        ux, uy, uz = vx / speed, vy / speed, vz / speed
        downstream_m = -(dx * ux + dy * uy + dz * uz)
        age_s = max(0.0, downstream_m) / speed
        sink = cfg.downwash_sink_mps * age_s
        px = dx + downstream_m * ux - sink * uz * ux
        py = dy + downstream_m * uy - sink * uz * uy
        pz = dz + downstream_m * uz + sink * (1.0 - uz * uz)
        radial_m = math.sqrt(px * px + py * py + pz * pz)
        horiz = math.hypot(ux, uy)
        if 0.0 < horiz <= 1e-6:
            raise ValueError("horizontal speed fraction must exceed 1e-6")
        if horiz > 1e-6:
            lx, ly = -uy / horiz, ux / horiz
            lateral_m = abs(px * lx + py * ly)
            vert_m = (-px * ux * uz - py * uy * uz) / horiz + pz * horiz
        else:
            lateral_m = math.hypot(px, py)
            vert_m = 0.0
    cone_r = 0.5 * source.wingspan_or_rotor_m + max(0.0, downstream_m) * math.tan(math.radians(cfg.cone_half_angle_deg))
    inside = 0.0 <= downstream_m <= cfg.max_wake_distance_m and radial_m <= cone_r
    return WakeConeGeometry(is_hover, downstream_m, lateral_m, vert_m, radial_m, cone_r, age_s, inside)


@dataclass(frozen=True)
class InducedVelocityReport:
    """Burnham-Hallock wake tangential velocity and decay report."""

    initial_circulation_m2_s: float
    decayed_circulation_m2_s: float
    core_radius_m: float
    tangential_velocity_mps: float
    axial_wash_mps: float
    effective_velocity_mps: float


def compute_induced_tangential_velocity(
    source: WakeSourceState,
    geometry: WakeConeGeometry,
    cfg: WakeTurbulenceConfig = WakeTurbulenceConfig(),
) -> InducedVelocityReport:
    """Compute decayed Burnham-Hallock tangential velocity and rotor wash."""
    validate_wake_turbulence_config(cfg)
    _validate_vec3(source.velocity_mps, "source.velocity_mps")
    _validate_source_aerodynamics(source)
    gravity = 9.80665
    speed = math.sqrt(sum(c * c for c in source.velocity_mps))
    diam = source.wingspan_or_rotor_m
    if geometry.is_hover_wash:
        disk_area = math.pi * (0.5 * diam) ** 2
        v_hover = math.sqrt((source.mass_kg * gravity) / (2.0 * cfg.air_density_kg_m3 * disk_area))
        gamma_0 = 2.0 * v_hover * diam
    else:
        span_eff = (math.pi / 4.0) * diam
        gamma_0 = (source.mass_kg * gravity) / (cfg.air_density_kg_m3 * span_eff * speed)
        v_hover = 0.0
    decay = math.exp(-cfg.eddy_decay_rate_per_s * geometry.wake_age_s)
    gamma_t = gamma_0 * decay
    core_r = cfg.vortex_core_radius_m + cfg.core_growth_rate * max(0.0, geometry.downstream_m)
    if geometry.downstream_m < 0.0 or geometry.downstream_m > cfg.max_wake_distance_m:
        return InducedVelocityReport(gamma_0, gamma_t, core_r, 0.0, 0.0, 0.0)
    r = geometry.radial_offset_m
    denom = r * r + core_r * core_r
    v_theta = (gamma_t / (2.0 * math.pi)) * (r / denom)
    v_axial = v_hover * decay * (core_r * core_r / denom) if geometry.is_hover_wash else 0.0
    return InducedVelocityReport(gamma_0, gamma_t, core_r, v_theta, v_axial, math.hypot(v_theta, v_axial))


@dataclass(frozen=True)
class SeparationAdvisory:
    """Safe lateral and vertical wake separation recommendation."""

    severity: WakeSeverity
    action: WakeAdvisoryAction
    required_lateral_m: float
    required_vertical_m: float
    lateral_delta_m: float
    vertical_delta_m: float
    reason: str


def recommend_wake_separation(
    geometry: WakeConeGeometry,
    velocity: InducedVelocityReport,
    cfg: WakeTurbulenceConfig = WakeTurbulenceConfig(),
) -> SeparationAdvisory:
    """Compute safe lateral/vertical separation deltas and avoidance advisory."""
    validate_wake_turbulence_config(cfg)
    req_lat = geometry.cone_radius_m + cfg.min_lateral_margin_m
    req_vert = geometry.cone_radius_m + cfg.min_vertical_margin_m
    if geometry.downstream_m < 0.0 or geometry.downstream_m > cfg.max_wake_distance_m:
        return SeparationAdvisory(WakeSeverity.NOMINAL, WakeAdvisoryAction.CLEAR, req_lat, req_vert, 0.0, 0.0, "outside_wake_range")
    lat_delta = max(0.0, req_lat - geometry.lateral_offset_m)
    vert_delta = max(0.0, req_vert - geometry.vertical_offset_m)
    v_eff = velocity.effective_velocity_mps
    if not math.isfinite(v_eff):
        raise ValueError("effective_velocity_mps must be finite")
    avoid = WakeAdvisoryAction.CLIMB_ABOVE_WAKE if (not geometry.is_hover_wash and vert_delta <= lat_delta) else WakeAdvisoryAction.OFFSET_LATERAL
    if geometry.inside_cone and v_eff >= cfg.critical_tangential_mps:
        return SeparationAdvisory(WakeSeverity.CRITICAL, WakeAdvisoryAction.HOLD_SEPARATION, req_lat, req_vert, lat_delta, vert_delta, "critical_wake_core")
    if geometry.inside_cone or v_eff >= cfg.warn_tangential_mps:
        return SeparationAdvisory(WakeSeverity.WARNING, avoid, req_lat, req_vert, lat_delta, vert_delta, "wake_cone_intrusion")
    if v_eff >= cfg.safe_tangential_mps or (geometry.lateral_offset_m < req_lat and geometry.vertical_offset_m < req_vert):
        return SeparationAdvisory(WakeSeverity.ADVISORY, avoid, req_lat, req_vert, lat_delta, vert_delta, "wake_buffer_margin")
    return SeparationAdvisory(WakeSeverity.NOMINAL, WakeAdvisoryAction.CLEAR, req_lat, req_vert, 0.0, 0.0, "separation_safe")


@dataclass(frozen=True)
class WakeTurbulenceReport:
    """Composite wake turbulence assessment for the dominant wake source."""

    timestamp_s: float
    dominant_source_id: str | None
    geometry: WakeConeGeometry | None
    velocity: InducedVelocityReport | None
    advisory: SeparationAdvisory
    hold_latched: bool


class WakeTurbulenceGuard:
    """Stateful wake vortex and rotor wash separation guard."""

    def __init__(self, config: WakeTurbulenceConfig = WakeTurbulenceConfig()) -> None:
        validate_wake_turbulence_config(config)
        self.config = config
        self._prev_ts: float | None = None
        self._confirm_count = 0
        self.hold_latched = False

    def reset(self) -> None:
        """Clear timestamp history and unlatch hold-separation state."""
        self._prev_ts = None
        self._confirm_count = 0
        self.hold_latched = False

    def assess_pair(self, source: WakeSourceState, follower: FollowerState) -> tuple[WakeConeGeometry, InducedVelocityReport, SeparationAdvisory]:
        """Evaluate wake geometry, induced velocity, and separation advisory for one pair."""
        geom = compute_wake_cone_geometry(source, follower, self.config)
        vel = compute_induced_tangential_velocity(source, geom, self.config)
        adv = recommend_wake_separation(geom, vel, self.config)
        return geom, vel, adv

    def evaluate(self, follower: FollowerState, sources: list[WakeSourceState], timestamp_s: float) -> WakeTurbulenceReport:
        """Evaluate all wake sources and return the highest-risk separation advisory."""
        if not math.isfinite(timestamp_s):
            raise ValueError("timestamp_s must be finite")
        if self._prev_ts is not None and timestamp_s <= self._prev_ts:
            raise ValueError("timestamp_s must be strictly increasing")
        self._prev_ts = timestamp_s
        rank = {WakeSeverity.NOMINAL: 0, WakeSeverity.ADVISORY: 1, WakeSeverity.WARNING: 2, WakeSeverity.CRITICAL: 3}
        best = max(
            ((s.source_id, *self.assess_pair(s, follower)) for s in sources if s.source_id != follower.follower_id),
            key=lambda item: (rank[item[3].severity], item[2].effective_velocity_mps),
            default=None,
        )
        if best is None:
            self._confirm_count = 0
            adv = SeparationAdvisory(WakeSeverity.NOMINAL, WakeAdvisoryAction.CLEAR, self.config.min_lateral_margin_m, self.config.min_vertical_margin_m, 0.0, 0.0, "no_sources")
            src_id = geom = vel = None
        else:
            src_id, geom, vel, adv = best
            self._confirm_count = self._confirm_count + 1 if adv.severity == WakeSeverity.CRITICAL else 0
            if self._confirm_count >= self.config.hold_confirm_steps:
                self.hold_latched = True
            elif adv.severity == WakeSeverity.CRITICAL:
                adv = SeparationAdvisory(WakeSeverity.WARNING, WakeAdvisoryAction.OFFSET_LATERAL, adv.required_lateral_m, adv.required_vertical_m, adv.lateral_delta_m, adv.vertical_delta_m, adv.reason)
        if self.hold_latched:
            adv = SeparationAdvisory(WakeSeverity.CRITICAL, WakeAdvisoryAction.HOLD_SEPARATION, adv.required_lateral_m, adv.required_vertical_m, adv.lateral_delta_m, adv.vertical_delta_m, "hold_latched")
        return WakeTurbulenceReport(timestamp_s, src_id, geom, vel, adv, self.hold_latched)
