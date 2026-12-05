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


def validate_icing_guard_config(cfg: IcingGuardConfig) -> None:
    """Validate OAT bands, dew-point spread, thrust drop, and pitot thresholds."""
    vals = (
        cfg.icing_min_oat_c, cfg.icing_max_oat_c, cfg.severe_min_oat_c,
        cfg.severe_max_oat_c, cfg.dewpoint_spread_warn_c, cfg.dewpoint_spread_severe_c,
        cfg.thrust_drop_warn_ratio, cfg.thrust_drop_critical_ratio,
        cfg.pitot_residual_warn_mps, cfg.pitot_residual_critical_mps,
        cfg.min_expected_airspeed_mps, cfg.ema_alpha,
    )
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("all numeric configuration values must be finite")
    if not (cfg.icing_min_oat_c <= cfg.severe_min_oat_c < cfg.severe_max_oat_c <= cfg.icing_max_oat_c):
        raise ValueError("OAT bands must satisfy icing_min <= severe_min < severe_max <= icing_max")
    if not (0.0 < cfg.dewpoint_spread_severe_c < cfg.dewpoint_spread_warn_c):
        raise ValueError("dewpoint spreads must satisfy 0 < severe < warn")
    if not (0.0 < cfg.thrust_drop_warn_ratio < cfg.thrust_drop_critical_ratio <= 1.0):
        raise ValueError("thrust drop ratios must satisfy 0 < warn < critical <= 1")
    if not (0.0 < cfg.pitot_residual_warn_mps < cfg.pitot_residual_critical_mps):
        raise ValueError("pitot residual thresholds must satisfy 0 < warn < critical")
    if cfg.min_expected_airspeed_mps <= 0.0 or not (0.0 < cfg.ema_alpha <= 1.0):
        raise ValueError("min_expected_airspeed_mps > 0 and ema_alpha in (0, 1] required")
    if cfg.latch_confirm_steps < 1:
        raise ValueError("latch_confirm_steps must be >= 1")


@dataclass(frozen=True)
class IcingSample:
    """Timestamped airframe icing, thrust efficiency, and airspeed sample."""

    timestamp_s: float
    oat_c: float
    dew_point_c: float
    pitot_airspeed_mps: float
    groundspeed_mps: float
    nominal_thrust_n: float
    actual_thrust_n: float
    wind_head_mps: float = 0.0
