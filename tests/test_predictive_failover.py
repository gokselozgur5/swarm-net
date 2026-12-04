"""Unit tests for predictive failover telemetry trend analyzer."""

import unittest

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


if __name__ == "__main__":
    unittest.main()
