import math
import pytest

from swarm_net.cell_voltage_balancer import (
    BalanceStatus,
    BalancerConfig,
    evaluate_pack_balance,
)


def test_rejects_empty_and_invalid_voltages() -> None:
    with pytest.raises(ValueError):
        evaluate_pack_balance([])
    with pytest.raises(ValueError):
        evaluate_pack_balance([3.8, math.nan])
    with pytest.raises(ValueError):
        evaluate_pack_balance([0.0, 3.8])


def test_balanced_pack_produces_no_bleed() -> None:
    report = evaluate_pack_balance([4.10, 4.11, 4.12])
    assert report.status == BalanceStatus.BALANCED
    assert report.bleed_mask == [False, False, False]


def test_balancing_and_critical_masks_bleed_high_cells() -> None:
    cfg = BalancerConfig()
    bal = evaluate_pack_balance([3.85, 3.90, 3.86], cfg)
    assert bal.status == BalanceStatus.BALANCING
    assert bal.bleed_mask == [False, True, False]

    crit = evaluate_pack_balance([3.70, 3.85, 3.92], cfg)
    assert crit.status == BalanceStatus.CRITICAL_IMBALANCE
    assert crit.bleed_mask == [False, True, True]


def test_finite_spread_stays_critical_and_nan_critical_delta_raises() -> None:
    report = evaluate_pack_balance([4.2, 4.0])
    assert report.status == BalanceStatus.CRITICAL_IMBALANCE
    assert report.delta_v == 0.20000000000000018

    cfg = BalancerConfig(critical_delta_v=float("nan"))
    with pytest.raises(ValueError):
        evaluate_pack_balance([4.2, 4.0], cfg)


def test_finite_spread_stays_balancing_and_nan_threshold_raises() -> None:
    report = evaluate_pack_balance([4.2, 4.15])
    assert report.status == BalanceStatus.BALANCING
    assert report.delta_v == 0.04999999999999982

    cfg = BalancerConfig(imbalance_threshold_v=float("nan"))
    with pytest.raises(ValueError):
        evaluate_pack_balance([4.2, 4.15], cfg)


def test_finite_spread_stays_balancing_and_nan_min_balance_raises() -> None:
    report = evaluate_pack_balance([4.2, 4.15])
    assert report.status == BalanceStatus.BALANCING
    assert report.delta_v == 0.04999999999999982

    cfg = BalancerConfig(min_balance_voltage_v=float("nan"))
    with pytest.raises(ValueError):
        evaluate_pack_balance([4.2, 4.15], cfg)


def test_non_positive_critical_delta_raises() -> None:
    from dataclasses import replace

    report = evaluate_pack_balance((4.00, 4.02))
    assert report.status == BalanceStatus.BALANCED

    negative = replace(BalancerConfig(), critical_delta_v=-0.01)
    with pytest.raises(ValueError):
        evaluate_pack_balance((4.00, 4.02), negative)

    zero = replace(BalancerConfig(), critical_delta_v=0.0)
    with pytest.raises(ValueError):
        evaluate_pack_balance((4.00, 4.02), zero)


def test_non_positive_imbalance_threshold_raises() -> None:
    from dataclasses import replace

    report = evaluate_pack_balance((4.00, 4.02))
    assert report.status == BalanceStatus.BALANCED

    negative = replace(BalancerConfig(), imbalance_threshold_v=-1.0)
    with pytest.raises(ValueError):
        evaluate_pack_balance((4.00, 4.02), negative)

    zero = replace(BalancerConfig(), imbalance_threshold_v=0.0)
    with pytest.raises(ValueError):
        evaluate_pack_balance((4.00, 4.02), zero)


def test_non_positive_min_balance_voltage_raises() -> None:
    from dataclasses import replace

    report = evaluate_pack_balance((3.50, 3.56))
    assert report.status == BalanceStatus.BALANCED

    negative = replace(BalancerConfig(), min_balance_voltage_v=-1.0)
    with pytest.raises(ValueError):
        evaluate_pack_balance((3.50, 3.56), negative)

    zero = replace(BalancerConfig(), min_balance_voltage_v=0.0)
    with pytest.raises(ValueError):
        evaluate_pack_balance((3.50, 3.56), zero)
