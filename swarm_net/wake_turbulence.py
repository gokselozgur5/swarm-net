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
