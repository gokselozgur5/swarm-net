"""RF link budget: FSPL, Fresnel clearance, thermal noise floor, SNR, and fade margin."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

SPEED_OF_LIGHT_MPS = 299_792_458.0
BOLTZMANN_J_PER_K = 1.380649e-23
STANDARD_TEMP_K = 290.0
DEFAULT_FRESNEL_CLEARANCE_RATIO = 0.6


@dataclass(frozen=True)
class LinkParams:
    """RF transmitter, propagation path, and receiver link parameters."""

    tx_power_dbm: float
    distance_m: float
    freq_hz: float
    bandwidth_hz: float
    tx_gain_dbi: float = 0.0
    rx_gain_dbi: float = 0.0
    tx_cable_loss_db: float = 0.0
    rx_cable_loss_db: float = 0.0
    noise_figure_db: float = 5.0
    required_snr_db: float = 10.0
    rx_sensitivity_dbm: Optional[float] = None
    temperature_k: float = STANDARD_TEMP_K
    extra_loss_db: float = 0.0


@dataclass(frozen=True)
class FresnelResult:
    """Fresnel zone radius and obstacle clearance check outcome."""

    zone: int
    radius_m: float
    min_clearance_m: float
    clearance_m: float
    clearance_ratio: float
    clearance_ok: bool


@dataclass(frozen=True)
class LinkBudgetReport:
    """End-to-end RF link budget, SNR, fade margin, and Fresnel summary."""

    eirp_dbm: float
    fspl_db: float
    rx_power_dbm: float
    thermal_noise_dbm: float
    noise_floor_dbm: float
    snr_db: float
    snr_margin_db: float
    sensitivity_margin_db: Optional[float]
    fade_margin_db: float
    viable: bool
    fresnel: Optional[FresnelResult] = None


def _require_positive(value: float, name: str) -> float:
    if not (math.isfinite(value) and value > 0.0):
        raise ValueError(f"{name} must be finite and positive")
    return float(value)


def _require_non_negative(value: float, name: str) -> float:
    if not (math.isfinite(value) and value >= 0.0):
        raise ValueError(f"{name} must be finite and non-negative")
    return float(value)


def _require_finite(value: float, name: str) -> float:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def validate_link_params(params: LinkParams) -> None:
    """Validate physical bounds for RF link budget parameters."""
    _require_finite(params.tx_power_dbm, "tx_power_dbm")
    _require_positive(params.distance_m, "distance_m")
    _require_positive(params.freq_hz, "freq_hz")
    _require_positive(params.bandwidth_hz, "bandwidth_hz")
    _require_finite(params.tx_gain_dbi, "tx_gain_dbi")
    _require_finite(params.rx_gain_dbi, "rx_gain_dbi")
    _require_non_negative(params.tx_cable_loss_db, "tx_cable_loss_db")
    _require_non_negative(params.rx_cable_loss_db, "rx_cable_loss_db")
    _require_non_negative(params.noise_figure_db, "noise_figure_db")
    _require_finite(params.required_snr_db, "required_snr_db")
    _require_positive(params.temperature_k, "temperature_k")
    _require_non_negative(params.extra_loss_db, "extra_loss_db")
    if params.rx_sensitivity_dbm is not None:
        _require_finite(params.rx_sensitivity_dbm, "rx_sensitivity_dbm")


def wavelength_m(freq_hz: float) -> float:
    """Compute carrier wavelength in meters."""
    return SPEED_OF_LIGHT_MPS / _require_positive(freq_hz, "freq_hz")


def fspl_db(distance_m: float, freq_hz: float) -> float:
    """Compute Free-Space Path Loss (FSPL) in dB."""
    d = _require_positive(distance_m, "distance_m")
    lam = wavelength_m(freq_hz)
    return 20.0 * math.log10(4.0 * math.pi * d / lam)


def eirp_dbm(params: LinkParams) -> float:
    """Compute Effective Isotropic Radiated Power (EIRP) in dBm."""
    validate_link_params(params)
    return params.tx_power_dbm + params.tx_gain_dbi - params.tx_cable_loss_db


def thermal_noise_floor_dbm(
    bandwidth_hz: float,
    noise_figure_db: float = 0.0,
    temperature_k: float = STANDARD_TEMP_K,
) -> float:
    """Compute receiver thermal noise floor (kTB + NF) in dBm."""
    bw = _require_positive(bandwidth_hz, "bandwidth_hz")
    nf = _require_non_negative(noise_figure_db, "noise_figure_db")
    temp = _require_positive(temperature_k, "temperature_k")
    thermal_dbm = 10.0 * math.log10(BOLTZMANN_J_PER_K * temp * bw * 1000.0)
    return thermal_dbm + nf


def received_power_dbm(params: LinkParams) -> float:
    """Compute expected received signal power in dBm."""
    radiated = eirp_dbm(params)
    path_loss = fspl_db(params.distance_m, params.freq_hz)
    return radiated + params.rx_gain_dbi - params.rx_cable_loss_db - path_loss - params.extra_loss_db


def fresnel_radius_m(d1_m: float, d2_m: float, freq_hz: float, zone: int = 1) -> float:
    """Compute the n-th Fresnel zone radius in meters at obstacle split (d1_m, d2_m)."""
    d1 = _require_positive(d1_m, "d1_m")
    d2 = _require_positive(d2_m, "d2_m")
    if isinstance(zone, bool) or not isinstance(zone, int) or zone < 1:
        raise ValueError("zone must be an integer >= 1")
    lam = wavelength_m(freq_hz)
    return math.sqrt(zone * lam * d1 * d2 / (d1 + d2))


def max_fresnel_radius_m(distance_m: float, freq_hz: float, zone: int = 1) -> float:
    """Compute maximum n-th Fresnel zone radius at path midpoint."""
    half = _require_positive(distance_m, "distance_m") * 0.5
    return fresnel_radius_m(half, half, freq_hz, zone=zone)


def check_fresnel_clearance(
    clearance_m: float,
    d1_m: float,
    d2_m: float,
    freq_hz: float,
    min_ratio: float = DEFAULT_FRESNEL_CLEARANCE_RATIO,
    zone: int = 1,
) -> FresnelResult:
    """Evaluate Fresnel zone clearance against minimum ratio (default 60%)."""
    clr = _require_finite(clearance_m, "clearance_m")
    ratio_req = _require_positive(min_ratio, "min_ratio")
    radius = fresnel_radius_m(d1_m, d2_m, freq_hz, zone=zone)
    min_req_m = ratio_req * radius
    ratio_actual = clr / radius
    return FresnelResult(
        zone=zone,
        radius_m=radius,
        min_clearance_m=min_req_m,
        clearance_m=clr,
        clearance_ratio=ratio_actual,
        clearance_ok=clr >= min_req_m,
    )


def evaluate_link_budget(
    params: LinkParams,
    obstacle_clearance_m: Optional[float] = None,
    d1_m: Optional[float] = None,
    min_fresnel_ratio: float = DEFAULT_FRESNEL_CLEARANCE_RATIO,
    min_fade_margin_db: float = 0.0,
) -> LinkBudgetReport:
    """Evaluate complete RF link budget, SNR, fade margin, and Fresnel clearance."""
    validate_link_params(params)
    min_margin = _require_finite(min_fade_margin_db, "min_fade_margin_db")
    fresnel: Optional[FresnelResult] = None
    if obstacle_clearance_m is not None:
        split_d1 = params.distance_m * 0.5 if d1_m is None else _require_positive(d1_m, "d1_m")
        if split_d1 >= params.distance_m:
            raise ValueError("d1_m must be strictly less than params.distance_m")
        fresnel = check_fresnel_clearance(
            obstacle_clearance_m, split_d1, params.distance_m - split_d1, params.freq_hz, min_ratio=min_fresnel_ratio
        )
    radiated = eirp_dbm(params)
    path_loss = fspl_db(params.distance_m, params.freq_hz)
    rx_power = received_power_dbm(params)
    thermal_dbm = thermal_noise_floor_dbm(params.bandwidth_hz, 0.0, params.temperature_k)
    noise_floor = thermal_dbm + params.noise_figure_db
    snr = rx_power - noise_floor
    snr_margin = snr - params.required_snr_db
    sens_margin = None if params.rx_sensitivity_dbm is None else rx_power - params.rx_sensitivity_dbm
    fade_margin = snr_margin if sens_margin is None else min(snr_margin, sens_margin)
    viable = (fade_margin >= min_margin) and (fresnel is None or fresnel.clearance_ok)
    return LinkBudgetReport(
        eirp_dbm=radiated, fspl_db=path_loss, rx_power_dbm=rx_power,
        thermal_noise_dbm=thermal_dbm, noise_floor_dbm=noise_floor, snr_db=snr,
        snr_margin_db=snr_margin, sensitivity_margin_db=sens_margin,
        fade_margin_db=fade_margin, viable=viable, fresnel=fresnel,
    )


def _required_rx_power_dbm(params: LinkParams, min_fade_margin_db: float) -> float:
    validate_link_params(params)
    margin = _require_finite(min_fade_margin_db, "min_fade_margin_db")
    noise_floor = thermal_noise_floor_dbm(params.bandwidth_hz, params.noise_figure_db, params.temperature_k)
    min_rx = noise_floor + params.required_snr_db
    if params.rx_sensitivity_dbm is not None:
        min_rx = max(min_rx, params.rx_sensitivity_dbm)
    return min_rx + margin


def max_range_m(params: LinkParams, min_fade_margin_db: float = 0.0) -> float:
    """Compute maximum free-space range in meters satisfying fade margin bounds."""
    target_rx = _required_rx_power_dbm(params, min_fade_margin_db)
    budget_without_fspl = eirp_dbm(params) + params.rx_gain_dbi - params.rx_cable_loss_db - params.extra_loss_db
    allowed_fspl = budget_without_fspl - target_rx
    return (wavelength_m(params.freq_hz) / (4.0 * math.pi)) * (10.0 ** (allowed_fspl / 20.0))


def min_required_tx_power_dbm(params: LinkParams, min_fade_margin_db: float = 0.0) -> float:
    """Compute minimum TX power in dBm to meet target fade margin at params.distance_m."""
    target_rx = _required_rx_power_dbm(params, min_fade_margin_db)
    path_loss = fspl_db(params.distance_m, params.freq_hz)
    total_loss = path_loss + params.tx_cable_loss_db + params.rx_cable_loss_db + params.extra_loss_db
    return target_rx + total_loss - params.tx_gain_dbi - params.rx_gain_dbi
