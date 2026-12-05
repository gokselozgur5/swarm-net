"""Airframe icing and pitot blockage detector with descend/RTH guard."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class IcingSeverity(str, Enum):
    """Airframe icing and pitot blockage severity levels."""

    NOMINAL = "nominal"
    ADVISORY = "advisory"
    WARNING = "warning"
    CRITICAL = "critical"


class IcingGuardAction(str, Enum):
    """Flight safety action recommended by the icing guard."""

    CONTINUE = "continue"
    ENABLE_PITOT_HEAT = "enable_pitot_heat"
    DESCEND_WARM_LAYER = "descend_warm_layer"
    RETURN_TO_HOME = "return_to_home"


@dataclass(frozen=True)
class IcingGuardConfig:
    """Validated thresholds for icing risk, thrust drop, and pitot residual."""

    icing_min_oat_c: float = -20.0
    icing_max_oat_c: float = 2.0
    severe_min_oat_c: float = -12.0
    severe_max_oat_c: float = 0.0
    dewpoint_spread_warn_c: float = 3.0
    dewpoint_spread_severe_c: float = 1.5
    thrust_drop_warn_ratio: float = 0.12
    thrust_drop_critical_ratio: float = 0.25
    pitot_residual_warn_mps: float = 3.5
    pitot_residual_critical_mps: float = 6.5
    min_expected_airspeed_mps: float = 8.0
    ema_alpha: float = 0.40
    latch_confirm_steps: int = 2
