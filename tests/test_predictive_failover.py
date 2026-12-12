"""Unit tests for predictive failover telemetry trend analyzer."""

import unittest

import pytest

from swarm_net.predictive_failover import (
    FailoverConfig,
    PredictiveFailoverAnalyzer,
    TelemetrySample,
)


class TestPredictiveFailover(unittest.TestCase):
    """Tests for PredictiveFailoverAnalyzer."""

    def test_stable_link_no_handoff(self) -> None:
        analyzer = PredictiveFailoverAnalyzer()
        for t in range(5):
            analyzer.record("d1", TelemetrySample(float(t), 80.0, -60.0, 0.02))
        pred = analyzer.evaluate("d1")
        self.assertFalse(pred.imminent_loss)
        self.assertFalse(pred.trigger_handoff)
        self.assertEqual(pred.reasons, ())

    def test_battery_drain_trend_triggers_handoff(self) -> None:
        cfg = FailoverConfig(window_size=4, horizon_sec=10.0, min_battery_pct=15.0)
        analyzer = PredictiveFailoverAnalyzer(cfg)
        for t, bat in [(0.0, 30.0), (1.0, 27.0), (2.0, 24.0), (3.0, 21.0)]:
            analyzer.record("d1", TelemetrySample(t, bat, -60.0, 0.01))
        pred = analyzer.evaluate("d1")
        self.assertTrue(pred.imminent_loss)
        self.assertTrue(pred.trigger_handoff)
        self.assertIn("battery_trend", pred.reasons)
        self.assertAlmostEqual(pred.time_to_failure_sec, 2.0, places=3)

    def test_rssi_and_packet_loss_threshold_triggers(self) -> None:
        analyzer = PredictiveFailoverAnalyzer()
        analyzer.record("d2", TelemetrySample(0.0, 70.0, -88.0, 0.40))
        pred = analyzer.evaluate("d2")
        self.assertTrue(pred.trigger_handoff)
        self.assertIn("rssi_threshold", pred.reasons)
        self.assertIn("packet_loss_threshold", pred.reasons)
        self.assertEqual(pred.time_to_failure_sec, 0.0)

    def test_record_rejects_non_finite_sample_before_store(self) -> None:
        analyzer = PredictiveFailoverAnalyzer()
        nan = float("nan")
        samples = [
            TelemetrySample(nan, 80.0, -40.0, 0.0),
            TelemetrySample(0.0, nan, -40.0, 0.0),
            TelemetrySample(0.0, 80.0, nan, 0.0),
            TelemetrySample(0.0, 80.0, -40.0, nan),
            TelemetrySample(0.0, float("inf"), -40.0, 0.0),
        ]
        for sample in samples:
            with self.assertRaises(ValueError):
                analyzer.record("d", sample)
        pred = analyzer.evaluate("d")
        self.assertFalse(pred.imminent_loss)
        self.assertFalse(pred.trigger_handoff)
        self.assertEqual(pred.reasons, ())

    def test_finite_battery_threshold_still_holds(self) -> None:
        low = PredictiveFailoverAnalyzer()
        low.record("d", TelemetrySample(0.0, 10.0, -40.0, 0.0))
        drained = low.evaluate("d")
        self.assertTrue(drained.imminent_loss)
        self.assertEqual(drained.reasons, ("battery_threshold",))
        self.assertEqual(drained.time_to_failure_sec, 0.0)
        healthy = PredictiveFailoverAnalyzer()
        healthy.record("d", TelemetrySample(0.0, 80.0, -40.0, 0.0))
        pred = healthy.evaluate("d")
        self.assertFalse(pred.imminent_loss)
        self.assertFalse(pred.trigger_handoff)
        self.assertEqual(pred.reasons, ())


def test_evaluate_rejects_non_finite_min_battery_pct() -> None:
    sample = TelemetrySample(0.0, 10.0, -50.0, 0.0)
    finite = PredictiveFailoverAnalyzer()
    finite.record("d", sample)
    pred = finite.evaluate("d")
    assert pred.imminent_loss is True
    assert pred.trigger_handoff is True
    assert pred.reasons == ("battery_threshold",)
    assert pred.time_to_failure_sec == 0.0
    broken = PredictiveFailoverAnalyzer(FailoverConfig(min_battery_pct=float("nan")))
    broken.record("d", sample)
    with pytest.raises(ValueError):
        broken.evaluate("d")


def test_evaluate_rejects_non_finite_min_rssi_dbm() -> None:
    sample = TelemetrySample(0.0, 50.0, -90.0, 0.0)
    finite = PredictiveFailoverAnalyzer()
    finite.record("d", sample)
    pred = finite.evaluate("d")
    assert pred.imminent_loss is True
    assert pred.trigger_handoff is True
    assert pred.reasons == ("rssi_threshold",)
    assert pred.time_to_failure_sec == 0.0
    broken = PredictiveFailoverAnalyzer(FailoverConfig(min_rssi_dbm=float("nan")))
    broken.record("d", sample)
    with pytest.raises(ValueError):
        broken.evaluate("d")


def test_evaluate_rejects_non_finite_horizon_sec() -> None:
    finite = PredictiveFailoverAnalyzer()
    finite.record("d", TelemetrySample(0.0, 20.0, -50.0, 0.0))
    finite.record("d", TelemetrySample(1.0, 16.0, -50.0, 0.0))
    pred = finite.evaluate("d")
    assert pred.imminent_loss is True
    assert pred.trigger_handoff is True
    assert pred.reasons == ("battery_trend",)
    assert pred.time_to_failure_sec == 0.25
    broken = PredictiveFailoverAnalyzer(FailoverConfig(horizon_sec=float("nan")))
    broken.record("d", TelemetrySample(0.0, 20.0, -50.0, 0.0))
    broken.record("d", TelemetrySample(1.0, 16.0, -50.0, 0.0))
    with pytest.raises(ValueError):
        broken.evaluate("d")


def test_evaluate_rejects_non_finite_max_packet_loss() -> None:
    sample = TelemetrySample(0.0, 50.0, -50.0, 0.5)
    finite = PredictiveFailoverAnalyzer()
    finite.record("d", sample)
    pred = finite.evaluate("d")
    assert pred.imminent_loss is True
    assert pred.trigger_handoff is True
    assert pred.reasons == ("packet_loss_threshold",)
    assert pred.time_to_failure_sec == 0.0
    broken = PredictiveFailoverAnalyzer(FailoverConfig(max_packet_loss=float("nan")))
    broken.record("d", sample)
    with pytest.raises(ValueError):
        broken.evaluate("d")


if __name__ == "__main__":
    unittest.main()
