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
    pub fn record(&mut self, ms: f64) {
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
        if self.count == 0 { 0.0 } else { self.total_ms / self.count as f64 }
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
        self.packets_sent += sent;
        self.packets_dropped += dropped;
    }

    pub fn record_step(&mut self, latency_ms: f64) {
        self.step_latency.record(latency_ms);
    }

    pub fn drop_rate(&self) -> f64 {
        let total = u128::from(self.packets_sent) + u128::from(self.packets_dropped);
        if total == 0 { 0.0 } else { self.packets_dropped as f64 / total as f64 }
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
    fn drop_rate_equal_max_counters_is_one_half() {
        let m = SwarmMetrics {
            packets_sent: u64::MAX,
            packets_dropped: u64::MAX,
            ..SwarmMetrics::default()
        };
        assert!((m.drop_rate() - 0.5).abs() < 1e-9);
    }
}
