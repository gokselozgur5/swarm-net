"""Tethered drone and UGV winch tension, wind sag, and flight envelope checks."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .models import Vec3


@dataclass(frozen=True)
class WinchConfig:
    """Physical limits and cable properties for a tethered drone winch."""

    max_tether_length_m: float = 120.0
    min_tension_n: float = 4.0
    max_tension_n: float = 180.0
    linear_mass_kg_per_m: float = 0.035
    drag_coeff: float = 1.1
    cable_diameter_m: float = 0.004
    air_density_kg_m3: float = 1.225
    min_ground_clearance_m: float = 1.5
    min_elevation_deg: float = 15.0
    gravity_mps2: float = 9.80665


@dataclass(frozen=True)
class TetherState:
    """Instantaneous UGV anchor, drone position, paid-out cable, and wind."""

    anchor: Vec3
    drone_pos: Vec3
    paid_out_length_m: float
    wind_mps: Vec3 = Vec3(0.0, 0.0, 0.0)


@dataclass(frozen=True)
class CatenaryEstimate:
    """Computed tether geometry, wind-induced sag, clearance, and tension."""

    chord_length_m: float
    horizontal_span_m: float
    altitude_agl_m: float
    elevation_deg: float
    slack_m: float
    lateral_wind_force_n: float
    tether_weight_n: float
    catenary_sag_m: float
    min_cable_clearance_m: float
    estimated_tension_n: float


def validate_winch_config(cfg: WinchConfig) -> None:
    """Validate winch limits and physical tether constants."""
    fields = (
        cfg.max_tether_length_m,
        cfg.min_tension_n,
        cfg.max_tension_n,
        cfg.linear_mass_kg_per_m,
        cfg.drag_coeff,
        cfg.cable_diameter_m,
        cfg.air_density_kg_m3,
        cfg.min_ground_clearance_m,
        cfg.min_elevation_deg,
        cfg.gravity_mps2,
    )
    if not all(math.isfinite(val) for val in fields):
        raise ValueError("winch config values must be finite")
    if cfg.max_tether_length_m <= 0.0:
        raise ValueError("max_tether_length_m must be positive")
    if cfg.min_tension_n <= 0.0 or cfg.max_tension_n <= cfg.min_tension_n:
        raise ValueError("tension bounds must satisfy 0 < min_tension_n < max_tension_n")
    if cfg.linear_mass_kg_per_m <= 0.0 or cfg.cable_diameter_m <= 0.0:
        raise ValueError("linear_mass_kg_per_m and cable_diameter_m must be positive")
    if cfg.air_density_kg_m3 < 0.0 or cfg.drag_coeff < 0.0 or cfg.gravity_mps2 <= 0.0:
        raise ValueError("air_density, drag_coeff must be non-negative and gravity positive")
    if cfg.min_ground_clearance_m < 0.0 or not (0.0 <= cfg.min_elevation_deg <= 90.0):
        raise ValueError("invalid ground clearance or elevation angle limit")


def compute_wind_drag_n(
    paid_out_length_m: float,
    anchor: Vec3,
    drone_pos: Vec3,
    wind_mps: Vec3,
    cfg: WinchConfig = WinchConfig(),
) -> float:
    """Compute cross-wind aerodynamic drag force (N) integrated along the tether."""
    validate_winch_config(cfg)
    if not all(math.isfinite(v) for v in (wind_mps.x, wind_mps.y, wind_mps.z)):
        raise ValueError("wind_mps components must be finite")
    if not math.isfinite(paid_out_length_m):
        raise ValueError("paid_out_length_m must be finite")
    if paid_out_length_m <= 0.0:
        return 0.0
    if not all(
        math.isfinite(v)
        for v in (anchor.x, anchor.y, anchor.z, drone_pos.x, drone_pos.y, drone_pos.z)
    ):
        raise ValueError("anchor and drone_pos components must be finite")
    dx, dy, dz = drone_pos.x - anchor.x, drone_pos.y - anchor.y, drone_pos.z - anchor.z
    chord = math.sqrt(dx * dx + dy * dy + dz * dz)
    wind_sq = wind_mps.x ** 2 + wind_mps.y ** 2 + wind_mps.z ** 2
    if 0.0 < chord <= 1e-9:
        raise ValueError("chord must exceed 1e-9")
    if chord <= 1e-9:
        v_perp_sq = wind_sq
    else:
        ux, uy, uz = dx / chord, dy / chord, dz / chord
        v_along = wind_mps.x * ux + wind_mps.y * uy + wind_mps.z * uz
        v_perp_sq = max(0.0, wind_sq - v_along * v_along)
    area_m2 = cfg.cable_diameter_m * paid_out_length_m
    return 0.5 * cfg.air_density_kg_m3 * v_perp_sq * cfg.drag_coeff * area_m2


def _min_parabolic_cable_z(z_anchor: float, z_drone: float, vertical_sag_m: float) -> float:
    """Return lowest cable elevation along a parabolic catenary profile."""
    if 0.0 < vertical_sag_m <= 1e-9:
        raise ValueError("vertical sag must exceed 1e-9")
    if vertical_sag_m <= 1e-9:
        return min(z_anchor, z_drone)
    dz = z_drone - z_anchor
    s_star = 0.5 - dz / (8.0 * vertical_sag_m)
    if 0.0 < s_star < 1.0:
        return z_anchor + dz * s_star - 4.0 * vertical_sag_m * s_star * (1.0 - s_star)
    return min(z_anchor, z_drone)


def estimate_catenary_and_tension(
    state: TetherState,
    cfg: WinchConfig = WinchConfig(),
) -> CatenaryEstimate:
    """Estimate tether catenary sag, lowest cable clearance, and winch tension."""
    validate_winch_config(cfg)
    if not math.isfinite(state.paid_out_length_m) or state.paid_out_length_m < 0.0:
        raise ValueError("paid_out_length_m must be finite and non-negative")
    chord = state.anchor.distance_to(state.drone_pos)
    if chord < 1e-6:
        raise ValueError("chord must be at least 1e-6")
    horiz = math.hypot(state.drone_pos.x - state.anchor.x, state.drone_pos.y - state.anchor.y)
    dz = state.drone_pos.z - state.anchor.z
    elev_rad = math.atan2(dz, horiz)
    elev_deg = math.degrees(elev_rad)
    slack = max(0.0, state.paid_out_length_m - chord)
    weight = cfg.linear_mass_kg_per_m * cfg.gravity_mps2 * state.paid_out_length_m
    weight_perp = weight * math.cos(elev_rad)
    weight_along = weight * max(0.0, math.sin(elev_rad))
    wind_force = compute_wind_drag_n(
        state.paid_out_length_m, state.anchor, state.drone_pos, state.wind_mps, cfg
    )
    eff_load = math.hypot(weight_perp, wind_force)
    raw_sag = 0.5 * state.paid_out_length_m if chord <= 1e-6 else math.sqrt(0.375 * chord * slack)
    sag = min(0.5 * state.paid_out_length_m, raw_sag)
    v_sag = sag * (weight_perp / eff_load) if eff_load > 1e-9 else sag
    min_z = _min_parabolic_cable_z(state.anchor.z, state.drone_pos.z, v_sag)
    if 0.0 < state.paid_out_length_m <= 1e-9:
        raise ValueError("paid_out_length_m must exceed 1e-9")
    if state.paid_out_length_m <= 1e-9:
        tension = 0.0
    elif state.paid_out_length_m < chord:
        tension = eff_load + weight_along + cfg.min_tension_n + 2500.0 * (chord - state.paid_out_length_m)
    else:
        tension = (eff_load * state.paid_out_length_m) / (8.0 * max(sag, 0.02)) + weight_along
    return CatenaryEstimate(
        chord, horiz, dz, elev_deg, slack, wind_force, weight, sag, min_z, tension
    )


@dataclass(frozen=True)
class EnvelopeStatus:
    """Flight envelope safety status and violation tags for tethered ops."""

    safe: bool
    tension_ok: bool
    length_ok: bool
    clearance_ok: bool
    elevation_ok: bool
    recommended_payout_m: float
    violations: tuple[str, ...]
    estimate: CatenaryEstimate


def recommended_winch_payout_m(
    anchor: Vec3,
    drone_pos: Vec3,
    target_sag_ratio: float = 0.02,
) -> float:
    """Return nominal winch payout length for a gentle target catenary sag."""
    if not (0.0 <= target_sag_ratio < 0.25):
        raise ValueError("target_sag_ratio must be in [0.0, 0.25)")
    chord = anchor.distance_to(drone_pos)
    return chord * (1.0 + (8.0 / 3.0) * target_sag_ratio * target_sag_ratio)


def check_tether_envelope(
    state: TetherState,
    cfg: WinchConfig = WinchConfig(),
) -> EnvelopeStatus:
    """Evaluate winch tension, cable length, clearance, and elevation envelope."""
    est = estimate_catenary_and_tension(state, cfg)
    rec_payout = recommended_winch_payout_m(state.anchor, state.drone_pos)
    within_max = state.paid_out_length_m <= cfg.max_tether_length_m
    if est.chord_length_m - 1e-6 <= state.paid_out_length_m < est.chord_length_m:
        raise ValueError("paid out length must cover the chord")
    covers_chord = state.paid_out_length_m >= est.chord_length_m - 1e-6 and state.paid_out_length_m > 0.0
    above_min_t = est.estimated_tension_n >= cfg.min_tension_n
    below_max_t = est.estimated_tension_n <= cfg.max_tension_n
    alt_ok = est.altitude_agl_m >= cfg.min_ground_clearance_m
    cable_ok = est.min_cable_clearance_m >= 0.0
    elevation_ok = est.elevation_deg >= cfg.min_elevation_deg
    rules = (
        (within_max, "max_tether_length_exceeded"),
        (covers_chord, "insufficient_payout_for_chord"),
        (above_min_t, "tension_below_min"),
        (below_max_t, "tension_above_max"),
        (alt_ok, "altitude_below_clearance"),
        (cable_ok, "cable_ground_snag_risk"),
        (elevation_ok, "elevation_below_min"),
    )
    violations = tuple(tag for ok, tag in rules if not ok)
    length_ok = within_max and covers_chord
    tension_ok = above_min_t and below_max_t
    clearance_ok = alt_ok and cable_ok
    safe = length_ok and tension_ok and clearance_ok and elevation_ok
    return EnvelopeStatus(safe, tension_ok, length_ok, clearance_ok, elevation_ok, rec_payout, violations, est)
