"""Propeller icing drag and hover-margin safety estimator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class IcingDragConfig:
    accretion_rate_coeff: float = 0.08
    drag_penalty_coeff: float = 0.45
    power_penalty_coeff: float = 0.65
    min_hover_margin_ratio: float = 0.15
    icing_temp_upper_c: float = 2.0
    icing_temp_lower_c: float = -20.0


@dataclass(frozen=True)
class IcingDragEstimate:
    ice_thickness_mm: float
    drag_factor: float
    power_penalty_factor: float
    effective_hover_margin: float
    safety_alert: bool


def estimate_icing_drag(
    lwc_g_m3: float,
    exposure_s: float,
    temp_c: float,
    base_hover_margin: float,
    config: IcingDragConfig = IcingDragConfig(),
) -> IcingDragEstimate:
    for val in (lwc_g_m3, exposure_s, temp_c, base_hover_margin):
        if not math.isfinite(val):
            raise ValueError("Inputs must be finite numbers.")
    if lwc_g_m3 < 0.0 or exposure_s < 0.0 or base_hover_margin < 0.0:
        raise ValueError("LWC, exposure, and base hover margin must be non-negative.")
    if not math.isfinite(config.min_hover_margin_ratio):
        raise ValueError("min_hover_margin_ratio must be finite")
    if config.min_hover_margin_ratio < 0.0:
        raise ValueError("min_hover_margin_ratio must be non-negative")
    if not math.isfinite(config.icing_temp_lower_c) or not math.isfinite(
        config.icing_temp_upper_c
    ):
        raise ValueError("icing temperature band must be finite")
    if config.icing_temp_lower_c > config.icing_temp_upper_c:
        raise ValueError("icing temperature band must be ordered")
    if not math.isfinite(config.accretion_rate_coeff):
        raise ValueError("accretion_rate_coeff must be finite")
    if config.accretion_rate_coeff < 0.0:
        raise ValueError("accretion_rate_coeff must be non-negative")
    if not math.isfinite(config.power_penalty_coeff):
        raise ValueError("power_penalty_coeff must be finite")
    if config.power_penalty_coeff < 0.0:
        raise ValueError("power_penalty_coeff must be non-negative")
    if not math.isfinite(config.drag_penalty_coeff):
        raise ValueError("drag_penalty_coeff must be finite")
    if config.drag_penalty_coeff < 0.0:
        raise ValueError("drag_penalty_coeff must be non-negative")

    in_band = config.icing_temp_lower_c <= temp_c <= config.icing_temp_upper_c
    ice_mm = (
        config.accretion_rate_coeff * lwc_g_m3 * (exposure_s / 60.0)
        if in_band
        else 0.0
    )
    drag_factor = 1.0 + config.drag_penalty_coeff * ice_mm
    power_factor = 1.0 + config.power_penalty_coeff * ice_mm
    eff_margin = max(0.0, base_hover_margin / power_factor)
    return IcingDragEstimate(
        ice_thickness_mm=ice_mm,
        drag_factor=drag_factor,
        power_penalty_factor=power_factor,
        effective_hover_margin=eff_margin,
        safety_alert=eff_margin < config.min_hover_margin_ratio,
    )
