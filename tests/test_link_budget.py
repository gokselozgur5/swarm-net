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


def test_fresnel_radius_and_60_percent_clearance() -> None:
    r1 = fresnel_radius_m(500.0, 500.0, 2.4e9, zone=1)
    r_mid = max_fresnel_radius_m(1000.0, 2.4e9, zone=1)
    assert math.isclose(r1, r_mid, rel_tol=1e-12)
    assert math.isclose(r1, 5.588, abs_tol=0.01)
    r2 = fresnel_radius_m(500.0, 500.0, 2.4e9, zone=2)
    assert math.isclose(r2, r1 * math.sqrt(2.0), rel_tol=1e-12)
    ok_res = check_fresnel_clearance(0.6 * r1, 500.0, 500.0, 2.4e9)
    assert ok_res.clearance_ok and math.isclose(ok_res.clearance_ratio, 0.6, rel_tol=1e-12)
    blocked = check_fresnel_clearance(0.59 * r1, 500.0, 500.0, 2.4e9)
    assert not blocked.clearance_ok
    below_los = check_fresnel_clearance(-1.0, 500.0, 500.0, 2.4e9)
    assert not below_los.clearance_ok and below_los.clearance_ratio < 0.0
    for bad_zone in (0, -1, True):
        with pytest.raises(ValueError):
            fresnel_radius_m(500.0, 500.0, 2.4e9, zone=bad_zone)


def test_link_budget_snr_fade_margin_and_solvers() -> None:
    params = LinkParams(
        tx_power_dbm=20.0, distance_m=1000.0, freq_hz=2.4e9, bandwidth_hz=20e6,
        tx_gain_dbi=2.0, rx_gain_dbi=2.0, noise_figure_db=5.0,
        required_snr_db=10.0, rx_sensitivity_dbm=-82.0, extra_loss_db=1.0,
    )
    report = evaluate_link_budget(params, obstacle_clearance_m=4.0, d1_m=500.0, min_fade_margin_db=3.0)
    assert report.viable
    assert report.fresnel is not None and report.fresnel.clearance_ok
    assert math.isclose(report.snr_db, report.rx_power_dbm - report.noise_floor_dbm, rel_tol=1e-12)
    assert math.isclose(report.fade_margin_db, min(report.snr_margin_db, report.sensitivity_margin_db), rel_tol=1e-12)
    obstructed = evaluate_link_budget(params, obstacle_clearance_m=2.0)
    assert not obstructed.viable and obstructed.fresnel is not None and not obstructed.fresnel.clearance_ok
    r_max = max_range_m(params, min_fade_margin_db=6.0)
    at_max = LinkParams(**{**params.__dict__, "distance_m": r_max})
    assert math.isclose(evaluate_link_budget(at_max).fade_margin_db, 6.0, abs_tol=1e-9)
    tx_min = min_required_tx_power_dbm(params, min_fade_margin_db=6.0)
    at_tx_min = LinkParams(**{**params.__dict__, "tx_power_dbm": tx_min})
    assert math.isclose(evaluate_link_budget(at_tx_min).fade_margin_db, 6.0, abs_tol=1e-9)
    with pytest.raises(ValueError):
        evaluate_link_budget(params, obstacle_clearance_m=4.0, d1_m=1000.0)
