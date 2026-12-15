"""Unit tests for swarm_net.tcas_resolution_advisory."""

import math

import pytest

from swarm_net.tcas_resolution_advisory import (
    TcasAdvisory,
    TcasConfig,
    modified_tau_s,
    solve_tcas_advisory,
)


def test_clear_on_nan_or_diverging() -> None:
    cfg = TcasConfig()
    assert solve_tcas_advisory(math.nan, -50.0, 1000.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.CLEAR
    assert solve_tcas_advisory(2000.0, 10.0, 1000.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.CLEAR


def test_ta_and_ra_climb_descend() -> None:
    cfg = TcasConfig()
    assert solve_tcas_advisory(3000.0, -100.0, 1000.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.TRAFFIC_ADVISORY
    assert solve_tcas_advisory(1000.0, -100.0, 1020.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.CLIMB
    assert solve_tcas_advisory(1000.0, -100.0, 980.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.DESCEND


def test_nan_tau_ta_raises_and_finite_cases_hold() -> None:
    assert solve_tcas_advisory(10000, -1, 100, 0, 100, 0) == TcasAdvisory.CLEAR
    assert solve_tcas_advisory(100, -10, 100, 0, 100, 0) == TcasAdvisory.CLIMB
    with pytest.raises(ValueError):
        solve_tcas_advisory(10000, -1, 100, 0, 100, 0, TcasConfig(tau_ta_s=float("nan")))


def test_nan_dmod_raises_and_finite_cases_hold() -> None:
    assert solve_tcas_advisory(10000, -1, 100, 0, 100, 0) == TcasAdvisory.CLEAR
    assert solve_tcas_advisory(100, -10, 100, 0, 100, 0) == TcasAdvisory.CLIMB
    with pytest.raises(ValueError):
        solve_tcas_advisory(10000, -1, 100, 0, 100, 0, TcasConfig(dmod_m=float("nan")))


def test_nan_tau_ra_raises_and_finite_cases_hold() -> None:
    assert solve_tcas_advisory(500, -10, 100, 0, 100, 0) == TcasAdvisory.TRAFFIC_ADVISORY
    assert solve_tcas_advisory(10000, -1, 100, 0, 100, 0) == TcasAdvisory.CLEAR
    assert solve_tcas_advisory(100, -10, 100, 0, 100, 0) == TcasAdvisory.CLIMB
    with pytest.raises(ValueError):
        solve_tcas_advisory(500, -10, 100, 0, 100, 0, TcasConfig(tau_ra_s=float("nan")))


def test_nan_zthr_raises_and_finite_cases_hold() -> None:
    assert solve_tcas_advisory(100, -10, 300, 0, 0, 0) == TcasAdvisory.LEVEL_OFF
    assert solve_tcas_advisory(500, -10, 100, 0, 100, 0) == TcasAdvisory.TRAFFIC_ADVISORY
    assert solve_tcas_advisory(100, -10, 100, 0, 100, 0) == TcasAdvisory.CLIMB
    with pytest.raises(ValueError):
        solve_tcas_advisory(100, -10, 300, 0, 0, 0, TcasConfig(zthr_m=float("nan")))


def test_level_off_when_vertically_separated() -> None:
    cfg = TcasConfig()
    assert solve_tcas_advisory(500.0, -100.0, 1200.0, 0.0, 1000.0, 0.0, cfg) == TcasAdvisory.LEVEL_OFF


def test_modified_tau_rejects_non_finite_range() -> None:
    assert modified_tau_s(300.0, -10.0, 150.0) == 15.0
    with pytest.raises(ValueError, match="range_m must be finite"):
        modified_tau_s(float("nan"), -10.0, 150.0)


def test_modified_tau_rejects_non_finite_dmod() -> None:
    assert modified_tau_s(300.0, -10.0, 150.0) == 15.0
    with pytest.raises(ValueError, match="dmod_m must be finite"):
        modified_tau_s(300.0, -10.0, float("nan"))


def test_modified_tau_rejects_nan_range_rate() -> None:
    assert modified_tau_s(300.0, -10.0, 150.0) == 15.0
    assert modified_tau_s(300.0, float("inf"), 150.0) == math.inf
    assert modified_tau_s(300.0, 0.0, 150.0) == math.inf
    with pytest.raises(ValueError, match="range_rate_mps must be finite"):
        modified_tau_s(300.0, float("nan"), 150.0)


def test_modified_tau_rejects_negative_infinite_range_rate() -> None:
    assert modified_tau_s(300.0, -10.0, 150.0) == 15.0
    assert modified_tau_s(300.0, float("inf"), 150.0) == math.inf
    assert modified_tau_s(300.0, 0.0, 150.0) == math.inf
    with pytest.raises(ValueError, match="range_rate_mps must be finite"):
        modified_tau_s(300.0, float("-inf"), 150.0)


def test_modified_tau_rejects_closing_rate_at_or_below_floor() -> None:
    range_m = 151.0
    dmod_m = 150.0
    assert modified_tau_s(range_m, 0.0, dmod_m) == math.inf
    assert modified_tau_s(range_m, 1.0, dmod_m) == math.inf
    with pytest.raises(ValueError, match="closing rate must exceed 1e-6"):
        modified_tau_s(range_m, -1e-6, dmod_m)
    assert modified_tau_s(range_m, -1.0000000000000002e-06, dmod_m) == 999999.9999999999
    assert modified_tau_s(range_m, -1.0, dmod_m) == 1.0
