"""Unit tests for swarm_net.gnss_raim_fault."""

import math
from swarm_net.gnss_raim_fault import RaimConfig, RaimResult, RaimStatus, detect_and_exclude


def test_clean_residuals_pass() -> None:
    res = detect_and_exclude([1, 2, 3, 4, 5, 6], [0.5, -0.4, 0.3, -0.2, 0.1, -0.3])
    assert res.status == RaimStatus.CLEAN
    assert res.excluded_prn is None


def test_single_fault_is_excluded() -> None:
    res = detect_and_exclude([1, 2, 3, 4, 5, 6], [0.4, -0.3, 25.0, 0.2, -0.1, 0.3])
    assert res.status == RaimStatus.FAULT_DETECTED
    assert res.excluded_prn == 3


def test_multi_fault_is_unrecoverable() -> None:
    res = detect_and_exclude([1, 2, 3, 4, 5, 6], [0.2, 20.0, 25.0, 0.1, -0.2, 0.3])
    assert res.status == RaimStatus.UNRECOVERABLE
    assert res.excluded_prn is None


def test_insufficient_sats_and_non_finite_guards() -> None:
    cfg = RaimConfig()
    assert detect_and_exclude([1, 2, 3, 4], [0.1] * 4, cfg).status == RaimStatus.INSUFFICIENT_SATS
    assert detect_and_exclude([1, 2, 3, 4, 5], [0.1, math.nan, 0.1, 0.1, 0.1], cfg).status == RaimStatus.UNRECOVERABLE


def test_non_finite_min_sats_is_insufficient() -> None:
    four = detect_and_exclude([1, 2, 3, 4], [0, 0, 0, 0])
    assert four == RaimResult(RaimStatus.INSUFFICIENT_SATS, 0.0, 0.0, None, None)
    five = detect_and_exclude([1, 2, 3, 4, 5], [0, 0, 0, 0, 0])
    assert five == RaimResult(RaimStatus.CLEAN, 0, 0.0, None, 1)
    nan_res = detect_and_exclude([1], [0.0], RaimConfig(min_sats=float("nan")))
    assert nan_res == RaimResult(RaimStatus.INSUFFICIENT_SATS, 0.0, 0.0, None, None)


def test_equal_abs_residual_keeps_lowest_index() -> None:
    cfg = RaimConfig(threshold=6.0)
    res = detect_and_exclude(
        [1, 2, 3, 4, 5, 6, 7, 8],
        [10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -10.0],
        cfg,
    )
    assert res.status == RaimStatus.FAULT_DETECTED
    assert res.excluded_prn == 1
