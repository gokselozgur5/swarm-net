"""Adaptive expanding-square and parallel-track SAR sweep planner."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from swarm_net.models import Vec3


class SweepMode(str, Enum):
    """Supported search-and-rescue sweep geometries."""

    EXPANDING_SQUARE = "expanding_square"
    PARALLEL_TRACK = "parallel_track"


class DetectionModel(str, Enum):
    """Probability-of-detection (POD) models as a function of coverage factor."""

    IAMSAR = "iamsar"
    RANDOM = "random"
    DEFINITE = "definite"


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_positive(value: float, name: str) -> None:
    _require_finite(value, name)
    if value <= 0.0:
        raise ValueError(f"{name} must be positive")


@dataclass(frozen=True)
class WindDrift:
    """Ambient wind and target surface drift parameters in ENU coordinates."""

    wind_x_mps: float = 0.0
    wind_y_mps: float = 0.0
    target_drift_x_mps: float = 0.0
    target_drift_y_mps: float = 0.0
    datum_elapsed_s: float = 0.0

    def __post_init__(self) -> None:
        for attr in ("wind_x_mps", "wind_y_mps", "target_drift_x_mps", "target_drift_y_mps", "datum_elapsed_s"):
            _require_finite(getattr(self, attr), attr)
        if self.datum_elapsed_s < 0.0:
            raise ValueError("datum_elapsed_s must be non-negative")


@dataclass(frozen=True)
class SweepWaypoint:
    """Navigable SAR waypoint with ground speed, heading, crab angle, and ETA."""

    position: Vec3
    eta_s: float
    ground_speed_mps: float
    heading_rad: float
    crab_angle_rad: float


@dataclass(frozen=True)
class SweepLeg:
    """Single wind-compensated sweep segment between consecutive waypoints."""

    index: int
    start: Vec3
    end: Vec3
    length_m: float
    duration_s: float
    heading_rad: float
    crab_angle_rad: float
    ground_speed_mps: float


@dataclass(frozen=True)
class SweepSpec:
    """Mission parameters for adaptive SAR sweep planning."""

    datum: Vec3
    area_width_m: float
    area_height_m: float
    sweep_width_m: float
    airspeed_mps: float
    altitude_m: float = 50.0
    overlap_ratio: float = 0.1
    target_pod: float | None = None
    heading_rad: float = 0.0
    initial_turn_sign: int = 1
    detection_model: DetectionModel = DetectionModel.IAMSAR

    def __post_init__(self) -> None:
        for attr in ("x", "y", "z"):
            _require_finite(getattr(self.datum, attr), f"datum.{attr}")
        for attr in ("area_width_m", "area_height_m", "sweep_width_m", "airspeed_mps"):
            _require_positive(getattr(self, attr), attr)
        _require_finite(self.altitude_m, "altitude_m")
        _require_finite(self.overlap_ratio, "overlap_ratio")
        _require_finite(self.heading_rad, "heading_rad")
        if self.altitude_m < 0.0:
            raise ValueError("altitude_m must be non-negative")
        if not (0.0 <= self.overlap_ratio < 0.9):
            raise ValueError("overlap_ratio must be in [0.0, 0.9)")
        if self.target_pod is not None:
            _require_finite(self.target_pod, "target_pod")
            if not (0.0 < self.target_pod < 1.0):
                raise ValueError("target_pod must be in (0.0, 1.0)")
        if self.initial_turn_sign not in (-1, 1):
            raise ValueError("initial_turn_sign must be -1 or 1")


@dataclass(frozen=True)
class CoverageMetrics:
    """Computed sweep spacing, coverage factor, POD, and mission totals."""

    track_spacing_m: float
    coverage_factor: float
    pod: float
    cumulative_pod: float
    swept_area_m2: float
    search_area_m2: float
    total_distance_m: float
    total_time_s: float


@dataclass(frozen=True)
class SweepPlan:
    """Complete SAR sweep plan with wind-compensated legs and POD metrics."""

    mode: SweepMode
    shifted_datum: Vec3
    waypoints: tuple[SweepWaypoint, ...]
    legs: tuple[SweepLeg, ...]
    metrics: CoverageMetrics


def compute_pod(
    coverage_factor: float,
    model: DetectionModel | str = DetectionModel.IAMSAR,
) -> float:
    """Compute Probability of Detection (POD) from coverage factor C = W / S."""
    _require_finite(coverage_factor, "coverage_factor")
    if coverage_factor < 0.0:
        raise ValueError("coverage_factor must be non-negative")
    det = DetectionModel(model)
    if det is DetectionModel.DEFINITE:
        return min(1.0, coverage_factor)
    if det is DetectionModel.RANDOM:
        return 1.0 - math.exp(-coverage_factor)
    return math.erf(0.5 * math.sqrt(math.pi) * coverage_factor)


def cumulative_pod(pass_pods: list[float] | tuple[float, ...]) -> float:
    """Combine independent sweep POD values via 1 - prod(1 - pod_i)."""
    miss_prob = 1.0
    for pod in pass_pods:
        _require_finite(pod, "pod")
        if not (0.0 <= pod <= 1.0):
            raise ValueError("each pod must be in [0.0, 1.0]")
        miss_prob *= 1.0 - pod
    return 1.0 - miss_prob


def required_track_spacing(
    sweep_width_m: float,
    target_pod: float,
    model: DetectionModel | str = DetectionModel.IAMSAR,
) -> float:
    """Solve track spacing S to achieve target POD for given sweep width W."""
    _require_positive(sweep_width_m, "sweep_width_m")
    _require_finite(target_pod, "target_pod")
    if not (0.0 < target_pod < 1.0):
        raise ValueError("target_pod must be in (0.0, 1.0)")
    det = DetectionModel(model)
    if det is DetectionModel.DEFINITE:
        cov = target_pod
    elif det is DetectionModel.RANDOM:
        cov = -math.log(1.0 - target_pod)
    else:
        lo, hi = 0.0, 10.0
        for _ in range(64):
            mid = 0.5 * (lo + hi)
            if compute_pod(mid, det) < target_pod:
                lo = mid
            else:
                hi = mid
        cov = 0.5 * (lo + hi)
    return sweep_width_m / cov


def resolve_track_spacing(spec: SweepSpec) -> float:
    """Return adaptive track spacing from target_pod or sweep-width overlap."""
    if spec.target_pod is not None:
        return required_track_spacing(spec.sweep_width_m, spec.target_pod, spec.detection_model)
    return spec.sweep_width_m * (1.0 - spec.overlap_ratio)


def advance_datum(datum: Vec3, drift: WindDrift, elapsed_s: float | None = None) -> Vec3:
    """Shift search datum forward by target surface drift over elapsed time."""
    dt = drift.datum_elapsed_s if elapsed_s is None else elapsed_s
    _require_finite(dt, "elapsed_s")
    if dt < 0.0:
        raise ValueError("elapsed_s must be non-negative")
    return Vec3(
        datum.x + drift.target_drift_x_mps * dt,
        datum.y + drift.target_drift_y_mps * dt,
        datum.z,
    )


def solve_wind_triangle(
    track_heading_rad: float,
    airspeed_mps: float,
    wind_x_mps: float,
    wind_y_mps: float,
) -> tuple[float, float, float]:
    """Compute (ground_speed_mps, body_heading_rad, crab_angle_rad) for a track."""
    _require_finite(track_heading_rad, "track_heading_rad")
    _require_positive(airspeed_mps, "airspeed_mps")
    _require_finite(wind_x_mps, "wind_x_mps")
    _require_finite(wind_y_mps, "wind_y_mps")
    if wind_x_mps == 0.0 and wind_y_mps == 0.0:
        return airspeed_mps, track_heading_rad, 0.0
    ux, uy = math.cos(track_heading_rad), math.sin(track_heading_rad)
    w_along = wind_x_mps * ux + wind_y_mps * uy
    w_cross = -wind_x_mps * uy + wind_y_mps * ux
    if abs(w_cross) >= airspeed_mps:
        raise ValueError("crosswind exceeds airspeed; track unachievable")
    v_along = math.sqrt(airspeed_mps * airspeed_mps - w_cross * w_cross)
    ground_speed = v_along + w_along
    if ground_speed <= 0.0:
        raise ValueError("headwind prevents positive ground speed")
    heading_rad = math.atan2(ground_speed * uy - wind_y_mps, ground_speed * ux - wind_x_mps)
    diff = heading_rad - track_heading_rad
    crab_rad = math.atan2(math.sin(diff), math.cos(diff))
    return ground_speed, heading_rad, crab_rad


def _rotate_local(x: float, y: float, heading_rad: float) -> tuple[float, float]:
    c, s = math.cos(heading_rad), math.sin(heading_rad)
    return c * x - s * y, s * x + c * y


def _compile_sweep_plan(
    mode: SweepMode,
    spec: SweepSpec,
    drift: WindDrift,
    points: list[Vec3],
    spacing: float,
    prior_pod: float = 0.0,
    compensate_live_drift: bool = False,
) -> SweepPlan:
    shifted_datum = advance_datum(Vec3(spec.datum.x, spec.datum.y, spec.altitude_m), drift)
    legs: list[SweepLeg] = []
    waypoints: list[SweepWaypoint] = []
    t_now = 0.0
    total_dist = 0.0
    cur = points[0]
    for nxt in points[1:]:
        dx, dy = nxt.x - cur.x, nxt.y - cur.y
        base_len = math.hypot(dx, dy)
        if 0.0 < base_len <= 1e-9:
            raise ValueError("segment length must exceed 1e-9")
        if base_len <= 1e-9:
            continue
        trk = math.atan2(dy, dx)
        gs, hdg, crab = solve_wind_triangle(trk, spec.airspeed_mps, drift.wind_x_mps, drift.wind_y_mps)
        end_pt = advance_datum(nxt, drift, t_now + base_len / gs) if compensate_live_drift else nxt
        seg_dx, seg_dy = end_pt.x - cur.x, end_pt.y - cur.y
        seg_len = math.hypot(seg_dx, seg_dy)
        trk = math.atan2(seg_dy, seg_dx)
        gs, hdg, crab = solve_wind_triangle(trk, spec.airspeed_mps, drift.wind_x_mps, drift.wind_y_mps)
        dur = seg_len / gs
        if not waypoints:
            waypoints.append(SweepWaypoint(cur, 0.0, gs, hdg, crab))
        t_now += dur
        total_dist += seg_len
        legs.append(SweepLeg(len(legs), cur, end_pt, seg_len, dur, hdg, crab, gs))
        waypoints.append(SweepWaypoint(end_pt, t_now, gs, hdg, crab))
        cur = end_pt
    cov = spec.sweep_width_m / spacing
    pod = compute_pod(cov, spec.detection_model)
    metrics = CoverageMetrics(
        spacing, cov, pod, cumulative_pod((prior_pod, pod)),
        total_dist * spec.sweep_width_m, spec.area_width_m * spec.area_height_m, total_dist, t_now,
    )
    return SweepPlan(mode, shifted_datum, tuple(waypoints), tuple(legs), metrics)


def plan_adaptive_expanding_square(
    spec: SweepSpec,
    drift: WindDrift | None = None,
    prior_pod: float = 0.0,
    compensate_live_drift: bool = False,
) -> SweepPlan:
    """Plan an adaptive expanding-square SAR sweep rotated to spec.heading_rad."""
    active_drift = drift or WindDrift()
    spacing = resolve_track_spacing(spec)
    datum = advance_datum(Vec3(spec.datum.x, spec.datum.y, spec.altitude_m), active_drift)
    span = max(spec.area_width_m, spec.area_height_m)
    ratio = span / spacing
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = whole
    half_loops = max(1, math.ceil(ratio))
    s_turn = float(spec.initial_turn_sign)
    dirs = ((1.0, 0.0), (0.0, s_turn), (-1.0, 0.0), (0.0, -s_turn))
    lx, ly = 0.0, 0.0
    points: list[Vec3] = [datum]
    for leg_idx in range(half_loops * 2):
        step = ((leg_idx // 2) + 1) * spacing
        dx, dy = dirs[leg_idx % 4]
        lx += dx * step
        ly += dy * step
        rx, ry = _rotate_local(lx, ly, spec.heading_rad)
        points.append(Vec3(datum.x + rx, datum.y + ry, spec.altitude_m))
    return _compile_sweep_plan(
        SweepMode.EXPANDING_SQUARE, spec, active_drift, points, spacing, prior_pod, compensate_live_drift
    )


def plan_parallel_track(
    spec: SweepSpec,
    drift: WindDrift | None = None,
    prior_pod: float = 0.0,
    compensate_live_drift: bool = False,
) -> SweepPlan:
    """Plan an adaptive parallel-track (creeping-line) SAR sweep."""
    active_drift = drift or WindDrift()
    spacing = resolve_track_spacing(spec)
    datum = advance_datum(Vec3(spec.datum.x, spec.datum.y, spec.altitude_m), active_drift)
    ratio = spec.area_height_m / spacing
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = whole
    n_tracks = max(1, math.ceil(ratio))
    step_y = spec.area_height_m / n_tracks
    half_w = 0.5 * spec.area_width_m
    half_h = 0.5 * spec.area_height_m
    points: list[Vec3] = []
    for row in range(n_tracks):
        offset = (row + 0.5) * step_y
        ly = (-half_h + offset) if spec.initial_turn_sign > 0 else (half_h - offset)
        x0, x1 = (-half_w, half_w) if row % 2 == 0 else (half_w, -half_w)
        for lx in (x0, x1):
            rx, ry = _rotate_local(lx, ly, spec.heading_rad)
            points.append(Vec3(datum.x + rx, datum.y + ry, spec.altitude_m))
    actual_spacing = step_y if n_tracks > 1 else spacing
    return _compile_sweep_plan(
        SweepMode.PARALLEL_TRACK, spec, active_drift, points, actual_spacing, prior_pod, compensate_live_drift
    )


def select_sweep_mode(spec: SweepSpec, datum_uncertainty_m: float = 0.0) -> SweepMode:
    """Choose expanding-square for localized datums and parallel-track otherwise."""
    _require_finite(datum_uncertainty_m, "datum_uncertainty_m")
    if datum_uncertainty_m < 0.0:
        raise ValueError("datum_uncertainty_m must be non-negative")
    aspect = max(spec.area_width_m, spec.area_height_m) / min(spec.area_width_m, spec.area_height_m)
    if datum_uncertainty_m <= 2.0 * spec.sweep_width_m and aspect <= 1.5:
        return SweepMode.EXPANDING_SQUARE
    return SweepMode.PARALLEL_TRACK


def plan_sar_sweep(
    spec: SweepSpec,
    mode: SweepMode | str | None = None,
    drift: WindDrift | None = None,
    datum_uncertainty_m: float = 0.0,
    prior_pod: float = 0.0,
    compensate_live_drift: bool = False,
) -> SweepPlan:
    """Plan an adaptive SAR sweep using explicit or automatically selected mode."""
    chosen = SweepMode(mode) if mode is not None else select_sweep_mode(spec, datum_uncertainty_m)
    if chosen is SweepMode.EXPANDING_SQUARE:
        return plan_adaptive_expanding_square(spec, drift, prior_pod, compensate_live_drift)
    return plan_parallel_track(spec, drift, prior_pod, compensate_live_drift)


def replan_remaining_sweep(
    spec: SweepSpec,
    prior_plan: SweepPlan,
    elapsed_s: float,
    updated_drift: WindDrift,
    new_target_pod: float | None = None,
    mode: SweepMode | str | None = None,
) -> SweepPlan:
    """Replan sweep under updated wind/drift while preserving earned POD."""
    _require_finite(elapsed_s, "elapsed_s")
    if elapsed_s < 0.0:
        raise ValueError("elapsed_s must be non-negative")
    total_t = prior_plan.metrics.total_time_s
    frac = min(1.0, elapsed_s / total_t) if total_t > 0.0 else 0.0
    plan_pod = prior_plan.metrics.pod
    prior_pod = (
        max(0.0, 1.0 - (1.0 - prior_plan.metrics.cumulative_pod) / (1.0 - plan_pod))
        if plan_pod < 1.0
        else 0.0
    )
    earned_pod = min(0.9999, 1.0 - (1.0 - prior_pod) * (1.0 - plan_pod * frac))
    rem_target = spec.target_pod
    if new_target_pod is not None:
        _require_finite(new_target_pod, "new_target_pod")
        if not (0.0 < new_target_pod < 1.0):
            raise ValueError("new_target_pod must be in (0.0, 1.0)")
        if new_target_pod > earned_pod:
            raw_target = 1.0 - (1.0 - new_target_pod) / (1.0 - earned_pod)
            if raw_target < 1e-4:
                raise ValueError("remaining pod target must be at least 1e-4")
            rem_target = max(1e-4, min(0.9999, 1.0 - (1.0 - new_target_pod) / (1.0 - earned_pod)))
    adapted = SweepSpec(
        spec.datum, spec.area_width_m, spec.area_height_m, spec.sweep_width_m,
        spec.airspeed_mps, spec.altitude_m, spec.overlap_ratio, rem_target,
        spec.heading_rad, spec.initial_turn_sign, spec.detection_model,
    )
    return plan_sar_sweep(adapted, mode=mode or prior_plan.mode, drift=updated_drift, prior_pod=earned_pod)
