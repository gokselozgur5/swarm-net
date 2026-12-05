"""LiPo thermal runaway early warning and emergency land guard."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class RunawaySeverity(str, Enum):
    """Thermal runaway risk severity levels."""

    NOMINAL = "nominal"
    ADVISORY = "advisory"
    WARNING = "warning"
    EMERGENCY_LAND = "emergency_land"


class LandGuardAction(str, Enum):
    """Flight safety action recommended by the thermal runaway guard."""

    CONTINUE = "continue"
    REDUCE_LOAD = "reduce_load"
    RETURN_TO_HOME = "return_to_home"
    EMERGENCY_LAND = "emergency_land"


@dataclass(frozen=True)
class ThermalRunawayConfig:
    """Validated thresholds for LiPo cell imbalance and thermal runaway detection."""

    warn_temp_c: float = 55.0
    critical_temp_c: float = 70.0
    runaway_temp_c: float = 85.0
    warn_slope_c_per_s: float = 0.25
    critical_slope_c_per_s: float = 0.60
    imbalance_warn_v: float = 0.12
    imbalance_critical_v: float = 0.25
    min_cell_critical_v: float = 3.10
    ema_alpha: float = 0.40
    latch_confirm_steps: int = 2

