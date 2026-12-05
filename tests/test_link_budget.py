"""Unit tests for RF link budget, Fresnel clearance, noise floor, and fade margin."""

import math
import pytest

from swarm_net.link_budget import (
    LinkParams,
    check_fresnel_clearance,
    eirp_dbm,
    evaluate_link_budget,
    fresnel_radius_m,
    fspl_db,
    max_fresnel_radius_m,
    max_range_m,
    min_required_tx_power_dbm,
    received_power_dbm,
    thermal_noise_floor_dbm,
    validate_link_params,
    wavelength_m,
)


def test_validation_rejects_invalid_link_params() -> None:
    base = LinkParams(tx_power_dbm=20.0, distance_m=1000.0, freq_hz=2.4e9, bandwidth_hz=20e6)
    validate_link_params(base)
    bad_cases = (
        LinkParams(tx_power_dbm=math.nan, distance_m=1000.0, freq_hz=2.4e9, bandwidth_hz=20e6),
        LinkParams(tx_power_dbm=20.0, distance_m=0.0, freq_hz=2.4e9, bandwidth_hz=20e6),
        LinkParams(tx_power_dbm=20.0, distance_m=1000.0, freq_hz=-1.0, bandwidth_hz=20e6),
        LinkParams(tx_power_dbm=20.0, distance_m=1000.0, freq_hz=2.4e9, bandwidth_hz=0.0),
        LinkParams(tx_power_dbm=20.0, distance_m=1000.0, freq_hz=2.4e9, bandwidth_hz=20e6, noise_figure_db=-1.0),
        LinkParams(tx_power_dbm=20.0, distance_m=1000.0, freq_hz=2.4e9, bandwidth_hz=20e6, tx_cable_loss_db=-0.5),
    )
    for bad in bad_cases:
        with pytest.raises(ValueError):
            validate_link_params(bad)


def test_fspl_eirp_and_thermal_noise_floor() -> None:
    assert math.isclose(wavelength_m(2.4e9), 0.12491352416666667, rel_tol=1e-9)
    assert math.isclose(fspl_db(1000.0, 2.4e9), 100.047, abs_tol=0.02)
    params = LinkParams(
        tx_power_dbm=20.0, distance_m=1000.0, freq_hz=2.4e9, bandwidth_hz=20e6,
        tx_gain_dbi=3.0, tx_cable_loss_db=1.0, rx_gain_dbi=2.0, rx_cable_loss_db=0.5,
    )
    assert math.isclose(eirp_dbm(params), 22.0, rel_tol=1e-12)
    assert math.isclose(received_power_dbm(params), 22.0 + 2.0 - 0.5 - fspl_db(1000.0, 2.4e9), rel_tol=1e-12)
    nf_1hz = thermal_noise_floor_dbm(1.0, noise_figure_db=0.0, temperature_k=290.0)
    assert math.isclose(nf_1hz, -173.977, abs_tol=0.01)
    assert math.isclose(thermal_noise_floor_dbm(20e6, noise_figure_db=5.0), nf_1hz + 73.0103 + 5.0, abs_tol=0.01)
