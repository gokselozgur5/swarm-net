"""Unit tests for real-time mission KPI aggregation and SLA scoring."""

import math
import sys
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


@pytest.mark.parametrize("values,weights,expected", [
    ([sys.float_info.max] * n, [1.0] * n, sys.float_info.max) for n in (1, 2, 3)
] + [
    ([0.0, sys.float_info.max, sys.float_info.max], [2.0, 1.0, 1.0], sys.float_info.max / 2),
    ([0.0, 8.0], [1.0, 3.0], 6.0),
    ([0.0, 0.0], [1.0, 2.0], 0.0),
])
def test_weighted_report_keeps_representable_mean(values, weights, expected):
    agg = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for value, weight in zip(values, weights, strict=True):
        agg.record(KpiSample(1.0, "archive", 0.0, 1.0, value, 1.0, weight))
    assert agg.evaluate().mean_formation_error_m == expected
    assert agg.node_breakdown()["archive"].mean_formation_error_m == expected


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
    unit = KpiWeights(1.0, 1.0, 1.0, 1.0)
    huge = KpiWeights(1e308, 1e308, 1e308, 1e308)
    assert huge.normalized() == pytest.approx(unit.normalized())
    perfect = compute_score_breakdown(0.0, 0.95, 0.0, 1.0, SlaPolicy())
    assert compute_weighted_sla_score(perfect, huge) == pytest.approx(
        compute_weighted_sla_score(perfect, unit)
    )


def test_large_sample_weights_preserve_means() -> None:
    obs = (0.05, 0.80, 1.5, 0.90)
    agg = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for t in (0.0, 1.0):
        agg.record(KpiSample(t, "uav-1", *obs, weight=1e308))
    snap = agg.evaluate()
    means = (
        snap.mean_packet_loss_rate,
        snap.mean_energy_efficiency,
        snap.mean_formation_error_m,
        snap.mean_completion_rate,
    )
    assert means == pytest.approx(obs)
    node = agg.node_breakdown()["uav-1"]
    node_means = (
        node.mean_packet_loss_rate,
        node.mean_energy_efficiency,
        node.mean_formation_error_m,
        node.mean_completion_rate,
    )
    assert node_means == pytest.approx(obs)
    assert math.isfinite(snap.sla_score)
    assert snap.sla_score == pytest.approx(node.sla_score)


def test_equal_packet_loss_reports_that_mean() -> None:
    agg = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for i in range(10):
        agg.record(KpiSample(float(i), f"node-{i}", 0.1, 1.0, 0.0, 1.0, 1.0))
    assert agg.evaluate().mean_packet_loss_rate == 0.1

    half = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for i in range(10):
        half.record(KpiSample(float(i), f"node-{i}", 0.5, 1.0, 0.0, 1.0, 1.0))
    assert half.evaluate().mean_packet_loss_rate == 0.5

    solo = SwarmKpiAggregator(SlaPolicy(window_s=None))
    solo.record(KpiSample(0.0, "solo", 0.1, 1.0, 0.0, 1.0, 1.0))
    assert solo.evaluate().mean_packet_loss_rate == 0.1

    mixed = SwarmKpiAggregator(SlaPolicy(window_s=None))
    mixed.record(KpiSample(0.0, "a", 0.1, 1.0, 0.0, 1.0, 1.0))
    mixed.record(KpiSample(1.0, "b", 0.2, 1.0, 0.0, 1.0, 1.0))
    assert mixed.evaluate().mean_packet_loss_rate == 0.15000000000000002


def test_equal_formation_reports_that_mean() -> None:
    agg = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for i in range(10):
        agg.record(KpiSample(float(i), f"node-{i}", 0.0, 1.0, 0.1, 1.0, 1.0))
    assert agg.evaluate().mean_formation_error_m == 0.1

    large = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for i in range(10):
        large.record(KpiSample(float(i), f"node-{i}", 0.0, 1.0, 3.7, 1.0, 1.0))
    assert large.evaluate().mean_formation_error_m == 3.7

    solo = SwarmKpiAggregator(SlaPolicy(window_s=None))
    solo.record(KpiSample(0.0, "solo", 0.0, 1.0, 0.1, 1.0, 1.0))
    assert solo.evaluate().mean_formation_error_m == 0.1

    mixed = SwarmKpiAggregator(SlaPolicy(window_s=None))
    mixed.record(KpiSample(0.0, "a", 0.0, 1.0, 0.1, 1.0, 1.0))
    mixed.record(KpiSample(1.0, "b", 0.0, 1.0, 0.2, 1.0, 1.0))
    assert mixed.evaluate().mean_formation_error_m == 0.15000000000000002


def test_equal_energy_reports_that_mean() -> None:
    agg = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for i in range(10):
        agg.record(KpiSample(float(i), f"node-{i}", 0.0, 0.1, 0.0, 1.0, 1.0))
    assert agg.evaluate().mean_energy_efficiency == 0.1

    half = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for i in range(10):
        half.record(KpiSample(float(i), f"node-{i}", 0.0, 0.5, 0.0, 1.0, 1.0))
    assert half.evaluate().mean_energy_efficiency == 0.5

    solo = SwarmKpiAggregator(SlaPolicy(window_s=None))
    solo.record(KpiSample(0.0, "solo", 0.0, 0.1, 0.0, 1.0, 1.0))
    assert solo.evaluate().mean_energy_efficiency == 0.1

    mixed = SwarmKpiAggregator(SlaPolicy(window_s=None))
    mixed.record(KpiSample(0.0, "a", 0.0, 0.1, 0.0, 1.0, 1.0))
    mixed.record(KpiSample(1.0, "b", 0.0, 0.2, 0.0, 1.0, 1.0))
    assert mixed.evaluate().mean_energy_efficiency == 0.15000000000000002


def test_equal_completion_reports_that_mean() -> None:
    agg = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for i in range(10):
        agg.record(KpiSample(float(i), f"node-{i}", 0.0, 1.0, 0.0, 0.1, 1.0))
    assert agg.evaluate().mean_completion_rate == 0.1

    half = SwarmKpiAggregator(SlaPolicy(window_s=None))
    for i in range(10):
        half.record(KpiSample(float(i), f"node-{i}", 0.0, 1.0, 0.0, 0.5, 1.0))
    assert half.evaluate().mean_completion_rate == 0.5

    solo = SwarmKpiAggregator(SlaPolicy(window_s=None))
    solo.record(KpiSample(0.0, "solo", 0.0, 1.0, 0.0, 0.1, 1.0))
    assert solo.evaluate().mean_completion_rate == 0.1

    mixed = SwarmKpiAggregator(SlaPolicy(window_s=None))
    mixed.record(KpiSample(0.0, "a", 0.0, 1.0, 0.0, 0.1, 1.0))
    mixed.record(KpiSample(1.0, "b", 0.0, 1.0, 0.0, 0.2, 1.0))
    assert mixed.evaluate().mean_completion_rate == 0.15000000000000002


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


def test_component_scoring_tiers_and_breaches() -> None:
    policy = SlaPolicy(
        max_packet_loss_rate=0.20,
        min_energy_efficiency=0.40,
        target_energy_efficiency=0.90,
        max_formation_error_m=4.0,
        min_completion_rate=0.50,
        target_completion_rate=1.00,
    )
    assert score_lower_is_better(0.0, 0.20) == 100.0
    assert score_lower_is_better(0.10, 0.20) == pytest.approx(50.0)
    assert score_lower_is_better(0.25, 0.20) == 0.0
    assert score_higher_is_better(0.30, 0.40, 0.90) == 0.0
    assert score_higher_is_better(0.65, 0.40, 0.90) == pytest.approx(50.0)
    assert score_higher_is_better(0.95, 0.40, 0.90) == 100.0

    perfect = compute_score_breakdown(0.0, 0.90, 0.0, 1.0, policy)
    assert compute_weighted_sla_score(perfect, policy.weights) == pytest.approx(100.0)
    assert classify_sla_tier(96.0, policy) == SlaTier.PLATINUM
    assert classify_sla_tier(85.0, policy) == SlaTier.GOLD
    assert classify_sla_tier(72.0, policy) == SlaTier.SILVER
    assert classify_sla_tier(55.0, policy) == SlaTier.BRONZE
    assert classify_sla_tier(49.9, policy) == SlaTier.BREACH

    breaches = detect_sla_breaches(0.25, 0.35, 4.5, 0.45, policy)
    assert breaches == (
        "packet_loss_exceeded",
        "energy_efficiency_below_floor",
        "formation_error_exceeded",
        "completion_rate_below_floor",
    )


def test_breach_labels_follow_named_policy_order() -> None:
    policy = SlaPolicy()
    pair = detect_sla_breaches(0.25, 0.35, 0.0, 1.0, policy)
    assert pair == (
        "packet_loss_exceeded",
        "energy_efficiency_below_floor",
    )
    labels = (
        "packet_loss_exceeded",
        "energy_efficiency_below_floor",
        "formation_error_exceeded",
        "completion_rate_below_floor",
    )
    doc = detect_sla_breaches.__doc__ or ""
    spots = [doc.find(label) for label in labels]
    assert all(spot >= 0 for spot in spots)
    assert spots == sorted(spots)


def test_classify_sla_tier_rejects_nonfinite_and_keeps_cutoffs() -> None:
    policy = SlaPolicy()
    assert classify_sla_tier(95.0, policy) == SlaTier.PLATINUM
    assert classify_sla_tier(85.0, policy) == SlaTier.GOLD
    assert classify_sla_tier(70.0, policy) == SlaTier.SILVER
    assert classify_sla_tier(50.0, policy) == SlaTier.BRONZE
    for bad in (math.inf, -math.inf, math.nan):
        with pytest.raises(ValueError, match="score must be finite"):
            classify_sla_tier(bad, policy)


def test_public_scoring_helpers_reject_non_finite() -> None:
    policy = SlaPolicy(
        max_packet_loss_rate=0.20,
        min_energy_efficiency=0.40,
        target_energy_efficiency=0.90,
        max_formation_error_m=4.0,
        min_completion_rate=0.50,
        target_completion_rate=1.00,
    )
    ok = (0.05, 0.65, 1.0, 0.75)
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            score_lower_is_better(bad, 0.20)
        with pytest.raises(ValueError):
            score_higher_is_better(bad, 0.40, 0.90)
        for idx, name in enumerate(
            ("packet_loss_rate", "energy_efficiency", "formation_error_m", "completion_rate")
        ):
            vals = list(ok)
            vals[idx] = bad
            with pytest.raises(ValueError):
                compute_score_breakdown(*vals, policy)
            with pytest.raises(ValueError):
                detect_sla_breaches(*vals, policy)


def test_aggregator_sliding_window_and_weighted_evaluation() -> None:
    policy = SlaPolicy(window_s=10.0)
    agg = SwarmKpiAggregator(policy=policy)
    agg.record(KpiSample(0.0, "uav-1", 0.15, 0.50, 4.0, 0.60, weight=1.0))
    agg.record_many([
        KpiSample(12.0, "uav-1", 0.0, 0.95, 0.0, 1.0, weight=3.0),
        KpiSample(15.0, "uav-2", 0.04, 0.95, 1.0, 1.0, weight=1.0),
    ])
    assert agg.sample_count == 2
    snap = agg.evaluate()
    assert snap.active_nodes == 2
    assert snap.mean_packet_loss_rate == pytest.approx(0.01)
    assert snap.mean_formation_error_m == pytest.approx(0.25)
    assert snap.tier == SlaTier.PLATINUM
    assert snap.sla_met is True
    assert snap.breaches == ()

    agg.record(KpiSample(20.0, "uav-3", 0.30, 0.95, 0.0, 1.0, weight=10.0))
    breached = agg.evaluate()
    assert "packet_loss_exceeded" in breached.breaches
    assert breached.sla_met is False

    agg.reset()
    assert agg.sample_count == 0
    assert agg.history == ()


def test_node_breakdown_trend_delta_and_empty_window() -> None:
    agg = SwarmKpiAggregator(SlaPolicy(window_s=10.0))
    with pytest.raises(ValueError):
        agg.evaluate()
    assert agg.trend_delta() is None

    agg.record(KpiSample(10.0, "uav-1", 0.0, 0.95, 0.0, 1.0))
    first = agg.evaluate()
    assert first.sla_score == pytest.approx(100.0)
    assert agg.trend_delta() is None

    agg.record(KpiSample(12.0, "uav-2", 0.20, 0.40, 5.0, 0.50))
    second = agg.evaluate()
    assert agg.trend_delta() == pytest.approx(second.sla_score - first.sla_score)

    nodes = agg.node_breakdown()
    assert nodes["uav-1"].tier == SlaTier.PLATINUM
    assert nodes["uav-2"].tier == SlaTier.BREACH
    assert nodes["uav-2"].sla_score == pytest.approx(0.0)

    expired = agg.evaluate(timestamp_s=100.0)
    assert expired.sample_count == 0
    assert expired.tier == SlaTier.BREACH
    assert expired.breaches == ("no_active_samples",)
    assert expired.sla_met is False


def test_historical_query_marks_discarded_interval_incomplete() -> None:
    agg = SwarmKpiAggregator(SlaPolicy(window_s=6.0))
    agg.record(KpiSample(0.0, "uav-1", 0.0, 0.95, 0.0, 1.0))
    agg.record(KpiSample(5.0, "uav-1", 0.0, 0.95, 0.0, 1.0))
    before = agg.evaluate(5.0)
    assert (before.window_start_s, before.window_end_s, before.sample_count) == (-1.0, 5.0, 2)
    assert before.history_complete is True
    assert agg.node_breakdown(5.0)["uav-1"].sample_count == 2
    assert agg.node_breakdown(5.0)["uav-1"].history_complete is True

    agg.record(KpiSample(10.0, "uav-1", 0.0, 0.95, 0.0, 1.0))
    after = agg.evaluate(5.0)
    assert (after.window_start_s, after.window_end_s) == (-1.0, 5.0)
    assert after.sample_count == 1
    assert after.history_complete is False
    assert after.sla_met is False
    assert agg.node_breakdown(5.0)["uav-1"].history_complete is False

    latest = agg.evaluate()
    assert (latest.window_start_s, latest.window_end_s, latest.sample_count) == (4.0, 10.0, 2)
    assert latest.history_complete is True
    assert latest.sla_met is True


def test_all_history_remembers_pruned_samples_until_reset() -> None:
    report = SwarmKpiAggregator(SlaPolicy(window_s=None))
    first = KpiSample(2.0, "sample", 0.0, 0.95, 100.0, 1.0)
    latest = KpiSample(10.0, "sample", 0.0, 0.95, 0.0, 1.0)
    report.record_many([first, latest])
    assert report.prune(2.0) == 0
    assert report.evaluate().history_complete
    assert report.prune(5.0) == 1
    current = report.evaluate()
    assert current.sample_count == 1
    assert not current.history_complete and not current.sla_met
    assert not report.node_breakdown()["sample"].history_complete
    assert report.evaluate(1.0).history_complete
    assert not report.evaluate(2.0).history_complete
    report.reset()
    report.record(latest)
    assert report.evaluate().history_complete


def test_all_history_window_starts_at_or_before_its_end() -> None:
    sample = lambda ts: KpiSample(ts, "uav-1", 0.0, 0.95, 0.0, 1.0)
    agg = SwarmKpiAggregator(SlaPolicy(window_s=None))
    agg.record(sample(10.0))
    early = agg.evaluate(5.0)
    assert (early.window_start_s, early.window_end_s, early.sample_count) == (5.0, 5.0, 0)
    assert early.breaches == ("no_active_samples",)

    agg.record(sample(20.0))
    between = agg.evaluate(15.0)
    assert (between.window_start_s, between.window_end_s, between.sample_count) == (10.0, 15.0, 1)
    at_first = agg.evaluate(10.0)
    assert (at_first.window_start_s, at_first.window_end_s, at_first.sample_count) == (10.0, 10.0, 1)

    finite = SwarmKpiAggregator(SlaPolicy(window_s=10.0))
    finite.record(sample(10.0))
    finite.evaluate(5.0)
    for snap in (*agg.history, *finite.history):
        assert snap.window_start_s <= snap.window_end_s


def test_history_retention_bounds_empty_and_populated_snapshots() -> None:
    sample = lambda ts: KpiSample(ts, "uav-1", 0.0, 0.95, 0.0, 1.0)
    bounded = SwarmKpiAggregator(SlaPolicy(window_s=1.0, history_limit=2))
    bounded.record(sample(0.0))
    first = bounded.evaluate(0.0)
    second = bounded.evaluate(0.5)
    empty = bounded.evaluate(10.0)
    bounded.record(sample(11.0))
    latest = bounded.evaluate(11.0)
    assert len(bounded.history) == 2
    assert bounded.history[0].timestamp_s == empty.timestamp_s
    assert bounded.history[1].timestamp_s == latest.timestamp_s
    assert bounded.history[0].sample_count == 0
    assert bounded.trend_delta() == pytest.approx(latest.sla_score - empty.sla_score)
    assert first.timestamp_s < second.timestamp_s < empty.timestamp_s

    compat = SwarmKpiAggregator(SlaPolicy(window_s=1.0))
    compat.record(sample(0.0))
    compat.evaluate(0.0)
    compat.evaluate(5.0)
    assert len(compat.history) == 2

    bounded.reset()
    assert bounded.sample_count == 0
    assert bounded.history == ()
    assert bounded.trend_delta() is None
