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
        let total = self.packets_sent + self.packets_dropped;
        if total == 0 { 0.0 } else { self.packets_dropped as f64 / total as f64 }
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}
