//! Lightweight swarm performance and health metrics collector.

/// Running summary of step latency samples in milliseconds.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LatencyStats {
    pub count: u64,
    pub total_ms: f64,
    pub min_ms: f64,
    pub max_ms: f64,
}

impl LatencyStats {
    /// Record a single latency sample in milliseconds.
    ///
    /// Non-finite and negative samples are ignored and leave the aggregate unchanged.
    pub fn record(&mut self, ms: f64) {
        if !ms.is_finite() || ms < 0.0 {
            return;
        }
        if self.count == 0 {
            self.min_ms = ms;
            self.max_ms = ms;
        } else {
            self.min_ms = self.min_ms.min(ms);
            self.max_ms = self.max_ms.max(ms);
        }
        self.count += 1;
        self.total_ms += ms;
    }

    /// Return the arithmetic mean latency in milliseconds.
    pub fn mean_ms(&self) -> f64 {
        if self.count == 0 {
            0.0
        } else {
            self.total_ms / self.count as f64
        }
    }
}

/// Aggregated counters and gauges for a swarm simulation or runtime.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SwarmMetrics {
    pub active_agents: usize,
    pub packets_sent: u64,
    pub packets_dropped: u64,
    pub step_latency: LatencyStats,
}

impl SwarmMetrics {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_active_agents(&mut self, count: usize) {
        self.active_agents = count;
    }

    pub fn inc_packets(&mut self, sent: u64, dropped: u64) {
        self.packets_sent = self.packets_sent.saturating_add(sent);
        self.packets_dropped = self.packets_dropped.saturating_add(dropped);
    }

    /// Record one step latency. Non-finite and negative samples are ignored.
    pub fn record_step(&mut self, latency_ms: f64) {
        self.step_latency.record(latency_ms);
    }

    pub fn drop_rate(&self) -> f64 {
        let total = u128::from(self.packets_sent) + u128::from(self.packets_dropped);
        if total == 0 {
            0.0
        } else {
            self.packets_dropped as f64 / total as f64
        }
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn latency_stats_tracks_min_max_mean() {
        let mut stats = LatencyStats::default();
        assert_eq!(stats.mean_ms(), 0.0);
        stats.record(10.0);
        stats.record(20.0);
        stats.record(30.0);
        assert_eq!(stats.count, 3);
        assert_eq!(stats.min_ms, 10.0);
        assert_eq!(stats.max_ms, 30.0);
        assert!((stats.mean_ms() - 20.0).abs() < 1e-9);
    }

    #[test]
    fn swarm_metrics_counters_drop_rate_and_reset() {
        let mut m = SwarmMetrics::new();
        assert_eq!(m.drop_rate(), 0.0);
        m.set_active_agents(12);
        m.inc_packets(90, 10);
        m.record_step(5.5);
        assert_eq!(m.active_agents, 12);
        assert!((m.drop_rate() - 0.1).abs() < 1e-9);
        assert_eq!(m.step_latency.count, 1);
        m.reset();
        assert_eq!(m, SwarmMetrics::default());
    }

    #[test]
    fn packet_counters_saturate_independently() {
        let mut metrics = SwarmMetrics::new();
        metrics.inc_packets(u64::MAX - 1, 3);
        metrics.inc_packets(2, 4);
        assert_eq!(
            (metrics.packets_sent, metrics.packets_dropped),
            (u64::MAX, 7)
        );

        metrics.inc_packets(0, u64::MAX);
        assert_eq!(metrics.packets_dropped, u64::MAX);
        assert_eq!(metrics.drop_rate(), 0.5);
    }

    #[test]
    fn drop_rate_equal_max_counters_is_one_half() {
        let m = SwarmMetrics {
            packets_sent: u64::MAX,
            packets_dropped: u64::MAX,
            ..SwarmMetrics::default()
        };
        assert!((m.drop_rate() - 0.5).abs() < 1e-9);
    }

    #[test]
    fn invalid_latency_does_not_corrupt_the_mean() {
        let mut stats = LatencyStats::default();
        stats.record(4.0);
        stats.record(f64::NAN);
        stats.record(8.0);
        assert_eq!(stats.count, 2);
        assert!((stats.mean_ms() - 6.0).abs() < 1e-9);

        stats.record(0.0);
        assert_eq!(stats.count, 3);
        let before = stats;
        for sample in [-1.0, f64::INFINITY, f64::NEG_INFINITY] {
            stats.record(sample);
        }
        assert_eq!(stats.count, before.count);
        assert_eq!(stats.total_ms, before.total_ms);
        assert_eq!(stats.min_ms, before.min_ms);
        assert_eq!(stats.max_ms, before.max_ms);

        let mut metrics = SwarmMetrics::new();
        metrics.record_step(4.0);
        metrics.record_step(f64::NAN);
        metrics.record_step(8.0);
        assert_eq!(metrics.step_latency.count, 2);
        assert!((metrics.step_latency.mean_ms() - 6.0).abs() < 1e-9);
    }
}
