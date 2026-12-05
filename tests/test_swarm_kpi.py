"""Unit tests for real-time mission KPI aggregation and SLA scoring."""

import math
import pytest

from swarm_net.swarm_kpi import (
    KpiSample,
    KpiWeights,
    SlaPolicy,
    SlaTier,
    SwarmKpiAggregator,
    classify_sla_tier,
    compute_score_breakdown,
    compute_weighted_sla_score,
    detect_sla_breaches,
    score_higher_is_better,
    score_lower_is_better,
)


def test_weights_and_policy_validation() -> None:
    assert KpiWeights(2.0, 2.0, 2.0, 2.0).normalized() == pytest.approx((0.25, 0.25, 0.25, 0.25))
    with pytest.raises(ValueError):
        KpiWeights(0.0, 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        KpiWeights(-0.1, 0.5, 0.3, 0.3)
    with pytest.raises(ValueError):
        SlaPolicy(max_packet_loss_rate=0.0)
    with pytest.raises(ValueError):
        SlaPolicy(min_energy_efficiency=0.8, target_energy_efficiency=0.7)
    with pytest.raises(ValueError):
        SlaPolicy(tier_cutoffs=(90.0, 92.0, 70.0, 50.0))


def test_sample_validation_and_from_counts() -> None:
    sample = KpiSample.from_counts(10.0, "uav-1", 100, 5, 80.0, 100.0, 1.2, 9, 10)
    assert (sample.packet_loss_rate, sample.energy_efficiency, sample.completion_rate) == pytest.approx(
        (0.05, 0.8, 0.9)
    )
    idle = KpiSample.from_counts(11.0, "uav-2", 0, 0, 0.0, 0.0, 0.0, 0, 0)
    assert (idle.packet_loss_rate, idle.energy_efficiency, idle.completion_rate) == (0.0, 1.0, 1.0)
    with pytest.raises(ValueError):
        KpiSample(1.0, " ", 0.1, 0.9, 0.5, 1.0)
    with pytest.raises(ValueError):
        KpiSample.from_counts(1.0, "uav-1", 10, 11, 1.0, 2.0, 0.0, 1, 1)
    with pytest.raises(ValueError):
        KpiSample(math.nan, "uav-1", 0.0, 1.0, 0.0, 1.0)
