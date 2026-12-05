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
