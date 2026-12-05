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
    if cfg.cable_length_m <= 0.0 or cfg.payload_mass_kg <= 0.0 or cfg.gravity_mps2 <= 0.0:
        raise ValueError("cable_length_m, payload_mass_kg, and gravity_mps2 must be positive")
    if not (0.0 < cfg.max_swing_deg < 90.0) or cfg.max_rate_deg_s <= 0.0:
        raise ValueError("max_swing_deg must be in (0, 90) and max_rate_deg_s positive")
    if cfg.min_tension_n <= 0.0 or cfg.max_tension_n <= cfg.min_tension_n:
        raise ValueError("tension bounds must satisfy 0 < min_tension_n < max_tension_n")
    if cfg.angle_gain < 0.0 or cfg.rate_gain < 0.0 or cfg.max_accel_cmd_mps2 <= 0.0:
        raise ValueError("gains must be non-negative and max_accel_cmd_mps2 positive")