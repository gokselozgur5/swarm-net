"""Unit tests for RF propagation models."""

import math
import pytest

from swarm_net.rf_propagation import (
    fresnel_clearance_ok,
    fresnel_radius_m,
    friis_path_loss_db,
    snr_link_budget_db,
)


def test_friis_path_loss_24ghz_1km():
    loss = friis_path_loss_db(1000.0, 2.4e9)
    assert math.isclose(loss, 100.04, abs_tol=0.1)


def test_friis_invalid_inputs():
    with pytest.raises(ValueError):
        friis_path_loss_db(0.0, 2.4e9)
    with pytest.raises(ValueError):
        friis_path_loss_db(100.0, -1.0)


def test_fresnel_radius_and_clearance():
    r1 = fresnel_radius_m(500.0, 500.0, 2.4e9)
    assert math.isclose(r1, 5.59, abs_tol=0.05)
    assert fresnel_clearance_ok(4.0, 500.0, 500.0, 2.4e9) is True
    assert fresnel_clearance_ok(2.0, 500.0, 500.0, 2.4e9) is False


def test_fresnel_invalid_inputs():
    with pytest.raises(ValueError):
        fresnel_radius_m(0.0, 500.0, 2.4e9)
    with pytest.raises(ValueError):
        fresnel_radius_m(500.0, 500.0, 2.4e9, zone=0)


def test_snr_link_budget_positive():
    snr = snr_link_budget_db(
        tx_power_dbm=20.0,
        tx_gain_dbi=2.0,
        rx_gain_dbi=2.0,
        distance_m=1000.0,
        freq_hz=2.4e9,
        bandwidth_hz=20e6,
        noise_figure_db=5.0,
    )
    assert math.isclose(snr, 20.0, abs_tol=0.5)


def test_snr_invalid_bandwidth():
    with pytest.raises(ValueError):
        snr_link_budget_db(20.0, 0.0, 0.0, 100.0, 2.4e9, 0.0)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_inputs_raise_value_error(bad):
    with pytest.raises(ValueError):
        friis_path_loss_db(bad, 2.4e9)
    with pytest.raises(ValueError):
        fresnel_radius_m(bad, 500.0, 2.4e9)
    with pytest.raises(ValueError):
        snr_link_budget_db(20.0, 0.0, 0.0, 100.0, 2.4e9, bad)


def test_fresnel_clearance_rejects_non_finite_clearance():
    assert fresnel_clearance_ok(100.0, 1000.0, 1000.0, 2.4e9) is True
    with pytest.raises(ValueError):
        fresnel_clearance_ok(float("nan"), 1000.0, 1000.0, 2.4e9)


def test_fresnel_clearance_rejects_non_finite_min_ratio():
    assert fresnel_clearance_ok(100.0, 1000.0, 1000.0, 2.4e9, 0.6) is True
    with pytest.raises(ValueError):
        fresnel_clearance_ok(100.0, 1000.0, 1000.0, 2.4e9, float("nan"))


def test_snr_rejects_non_finite_noise_figure():
    snr = snr_link_budget_db(20, 2, 2, 1000, 2.4e9, 1e6, 5.0)
    assert snr == 32.9479919438845
    with pytest.raises(ValueError):
        snr_link_budget_db(20, 2, 2, 1000, 2.4e9, 1e6, float("nan"))


def test_snr_rejects_non_finite_tx_power():
    snr = snr_link_budget_db(20, 2, 2, 1000, 2.4e9, 1e6, 5.0)
    assert snr == 32.9479919438845
    with pytest.raises(ValueError):
        snr_link_budget_db(float("nan"), 2, 2, 1000, 2.4e9, 1e6, 5.0)


def test_snr_rejects_non_finite_tx_gain():
    snr = snr_link_budget_db(20, 2, 2, 1000, 2.4e9, 1e6, 5.0)
    assert snr == 32.9479919438845
    with pytest.raises(ValueError):
        snr_link_budget_db(20, float("nan"), 2, 1000, 2.4e9, 1e6, 5.0)


def test_snr_rejects_non_finite_rx_gain():
    snr = snr_link_budget_db(20, 2, 2, 1000, 2.4e9, 1e6, 5.0)
    assert snr == 32.9479919438845
    with pytest.raises(ValueError):
        snr_link_budget_db(20, 2, float("nan"), 1000, 2.4e9, 1e6, 5.0)
