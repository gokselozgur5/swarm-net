"""Slung-load anti-sway damping controller and swing safety envelope."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SlingConfig:
    """Physical tether, payload, and controller limits for slung-load ops."""

    cable_length_m: float = 4.0
    payload_mass_kg: float = 2.5
    max_swing_deg: float = 20.0
    max_rate_deg_s: float = 45.0
    min_tension_n: float = 5.0
    max_tension_n: float = 120.0
    angle_gain: float = 1.2
    rate_gain: float = 0.8
    max_accel_cmd_mps2: float = 6.0
    gravity_mps2: float = 9.80665


@dataclass(frozen=True)
class SlingState:
    """Instantaneous 2-axis payload swing angles, rates, and heave accel."""

    theta_x_rad: float
    theta_y_rad: float
    omega_x_rad_s: float
    omega_y_rad_s: float
    vertical_accel_mps2: float = 0.0


def validate_sling_config(cfg: SlingConfig) -> None:
    """Validate physical sling parameters, tension limits, and gains."""
    values = (
        cfg.cable_length_m,
        cfg.payload_mass_kg,
        cfg.max_swing_deg,
        cfg.max_rate_deg_s,
        cfg.min_tension_n,
        cfg.max_tension_n,
        cfg.angle_gain,
        cfg.rate_gain,
        cfg.max_accel_cmd_mps2,
        cfg.gravity_mps2,
    )
    if not all(math.isfinite(v) for v in values):
        raise ValueError("all sling config fields must be finite")
    if cfg.cable_length_m <= 0.0 or cfg.payload_mass_kg <= 0.0 or cfg.gravity_mps2 <= 0.0:
        raise ValueError("cable_length_m, payload_mass_kg, and gravity_mps2 must be positive")
    if not (0.0 < cfg.max_swing_deg < 90.0) or cfg.max_rate_deg_s <= 0.0:
        raise ValueError("max_swing_deg must be in (0, 90) and max_rate_deg_s positive")
    if cfg.min_tension_n <= 0.0 or cfg.max_tension_n <= cfg.min_tension_n:
        raise ValueError("tension bounds must satisfy 0 < min_tension_n < max_tension_n")
    if cfg.angle_gain < 0.0 or cfg.rate_gain < 0.0 or cfg.max_accel_cmd_mps2 <= 0.0:
        raise ValueError("gains must be non-negative and max_accel_cmd_mps2 positive")



def validate_sling_state(state: SlingState) -> None:
    """Validate finite pendulum state and sub-hemisphere swing angles."""
    values = (state.theta_x_rad, state.theta_y_rad, state.omega_x_rad_s, state.omega_y_rad_s, state.vertical_accel_mps2)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("all sling state fields must be finite")
    if abs(state.theta_x_rad) >= math.pi * 0.5 or abs(state.theta_y_rad) >= math.pi * 0.5:
        raise ValueError("swing angles must stay strictly within (-pi/2, pi/2)")


@dataclass(frozen=True)
class TensionEstimate:
    """Estimated tether tension, swing kinematics, and tension safety flags."""

    cable_tension_n: float
    total_swing_deg: float
    total_rate_deg_s: float
    tension_ok: bool
    slack_risk: bool
    overload_risk: bool


def compute_total_swing_rad(theta_x_rad: float, theta_y_rad: float) -> float:
    """Return total cone angle from vertical for 2-axis pendulum angles."""
    if not math.isfinite(theta_x_rad) or not math.isfinite(theta_y_rad):
        raise ValueError("swing angles must be finite")
    cos_cone = max(-1.0, min(1.0, math.cos(theta_x_rad) * math.cos(theta_y_rad)))
    return math.acos(cos_cone)


def estimate_cable_tension(state: SlingState, cfg: SlingConfig = SlingConfig()) -> TensionEstimate:
    """Estimate instantaneous slung-load cable tension and risk flags."""
    validate_sling_config(cfg)
    validate_sling_state(state)
    swing_rad = compute_total_swing_rad(state.theta_x_rad, state.theta_y_rad)
    rate_rad_s = math.hypot(state.omega_x_rad_s, state.omega_y_rad_s)
    effective_g = cfg.gravity_mps2 + state.vertical_accel_mps2
    raw_tension = cfg.payload_mass_kg * (effective_g * math.cos(swing_rad) + cfg.cable_length_m * rate_rad_s**2)
    tension_n = max(0.0, raw_tension)
    slack = tension_n < cfg.min_tension_n
    overload = tension_n > cfg.max_tension_n
    return TensionEstimate(
        tension_n, math.degrees(swing_rad), math.degrees(rate_rad_s), not slack and not overload, slack, overload
    )


@dataclass(frozen=True)
class DampingCommand:
    """Horizontal UAV acceleration command to damp slung-load pendulum swing."""

    accel_x_mps2: float
    accel_y_mps2: float
    saturated: bool
    natural_freq_rad_s: float
    damping_ratio: float


def compute_damping_command(state: SlingState, cfg: SlingConfig = SlingConfig()) -> DampingCommand:
    """Compute bounded horizontal pivot acceleration opposing load swing and rate."""
    validate_sling_config(cfg)
    validate_sling_state(state)
    omega_n = math.sqrt(cfg.gravity_mps2 / cfg.cable_length_m)
    rate_scale = math.sqrt(cfg.gravity_mps2 * cfg.cable_length_m)
    raw_ax = cfg.angle_gain * cfg.gravity_mps2 * math.sin(state.theta_x_rad) + cfg.rate_gain * rate_scale * state.omega_x_rad_s
    raw_ay = cfg.angle_gain * cfg.gravity_mps2 * math.sin(state.theta_y_rad) + cfg.rate_gain * rate_scale * state.omega_y_rad_s
    mag = math.hypot(raw_ax, raw_ay)
    saturated = mag > cfg.max_accel_cmd_mps2
    scale = cfg.max_accel_cmd_mps2 / mag if saturated else 1.0
    damping_ratio = 0.5 * cfg.rate_gain / math.sqrt(1.0 + cfg.angle_gain)
    return DampingCommand(raw_ax * scale, raw_ay * scale, saturated, omega_n, damping_ratio)


@dataclass(frozen=True)
class SlingEnvelopeStatus:
    """Safe swing envelope assessment combining angle, rate, and tension."""

    safe: bool
    angle_ok: bool
    rate_ok: bool
    tension_ok: bool
    swing_margin_deg: float
    violations: tuple[str, ...]
    tension: TensionEstimate
    command: DampingCommand


def evaluate_sling_envelope(state: SlingState, cfg: SlingConfig = SlingConfig()) -> SlingEnvelopeStatus:
    """Evaluate slung-load swing angle, angular rate, and cable tension limits."""
    tension = estimate_cable_tension(state, cfg)
    command = compute_damping_command(state, cfg)
    angle_ok = tension.total_swing_deg <= cfg.max_swing_deg
    rate_ok = tension.total_rate_deg_s <= cfg.max_rate_deg_s
    rules = (
        (angle_ok, "swing_angle_exceeded"),
        (rate_ok, "swing_rate_exceeded"),
        (not tension.slack_risk, "cable_slack_risk"),
        (not tension.overload_risk, "cable_overload_risk"),
    )
    violations = tuple(tag for ok, tag in rules if not ok)
    margin = cfg.max_swing_deg - tension.total_swing_deg
    safe = angle_ok and rate_ok and tension.tension_ok
    return SlingEnvelopeStatus(safe, angle_ok, rate_ok, tension.tension_ok, margin, violations, tension, command)
