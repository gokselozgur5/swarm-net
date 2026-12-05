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
