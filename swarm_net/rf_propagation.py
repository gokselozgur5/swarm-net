"""RF propagation models: Friis path loss, Fresnel clearance, and SNR link budget."""

from __future__ import annotations

import math

SPEED_OF_LIGHT_MPS = 299_792_458.0
BOLTZMANN_DBM_HZ = -174.0


def _is_positive_finite(value: float) -> bool:
    return math.isfinite(value) and value > 0.0


def friis_path_loss_db(distance_m: float, freq_hz: float) -> float:
    """Compute free-space path loss in dB using the Friis equation."""
    if not (_is_positive_finite(distance_m) and _is_positive_finite(freq_hz)):
        raise ValueError("distance_m and freq_hz must be positive and finite")
    wavelength = SPEED_OF_LIGHT_MPS / freq_hz
    return 20.0 * math.log10(4.0 * math.pi * distance_m / wavelength)


def fresnel_radius_m(d1_m: float, d2_m: float, freq_hz: float, zone: int = 1) -> float:
    """Compute the n-th Fresnel zone radius in meters at point (d1_m, d2_m)."""
    if not (_is_positive_finite(d1_m) and _is_positive_finite(d2_m) and _is_positive_finite(freq_hz)) or zone < 1:
        raise ValueError("d1_m, d2_m, freq_hz must be positive finite and zone >= 1")
    wavelength = SPEED_OF_LIGHT_MPS / freq_hz
    return math.sqrt(zone * wavelength * d1_m * d2_m / (d1_m + d2_m))


def fresnel_clearance_ok(
    clearance_m: float,
    d1_m: float,
    d2_m: float,
    freq_hz: float,
    min_ratio: float = 0.6,
) -> bool:
    """Return True when obstacle clearance meets min_ratio of first Fresnel radius."""
    if not math.isfinite(clearance_m):
        raise ValueError("clearance_m must be finite")
    if not math.isfinite(min_ratio):
        raise ValueError("min_ratio must be finite")
    return clearance_m >= min_ratio * fresnel_radius_m(d1_m, d2_m, freq_hz, zone=1)


def snr_link_budget_db(
    tx_power_dbm: float,
    tx_gain_dbi: float,
    rx_gain_dbi: float,
    distance_m: float,
    freq_hz: float,
    bandwidth_hz: float,
    noise_figure_db: float = 5.0,
) -> float:
    """Compute received SNR in dB from Friis path loss and thermal noise floor."""
    if not _is_positive_finite(bandwidth_hz):
        raise ValueError("bandwidth_hz must be positive and finite")
    fspl = friis_path_loss_db(distance_m, freq_hz)
    if not math.isfinite(tx_power_dbm):
        raise ValueError("tx_power_dbm must be finite")
    if not math.isfinite(tx_gain_dbi):
        raise ValueError("tx_gain_dbi must be finite")
    if not math.isfinite(rx_gain_dbi):
        raise ValueError("rx_gain_dbi must be finite")
    rx_power_dbm = tx_power_dbm + tx_gain_dbi + rx_gain_dbi - fspl
    if not math.isfinite(noise_figure_db):
        raise ValueError("noise_figure_db must be finite")
    noise_floor_dbm = BOLTZMANN_DBM_HZ + 10.0 * math.log10(bandwidth_hz) + noise_figure_db
    return rx_power_dbm - noise_floor_dbm
