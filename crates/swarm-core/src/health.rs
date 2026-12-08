//! Node health monitoring, heartbeat staleness detection, and liveness scoring.

use std::collections::HashMap;

/// Health classification for a swarm node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeStatus {
    Healthy,
    Degraded,
    Critical,
    Offline,
}

/// Configuration thresholds for health evaluation.
///
/// `stale_timeout_ms` must be strictly below `offline_timeout_ms` so Critical
/// stays reachable. `min_healthy_score` must be finite and in `0.0..=1.0`.
#[derive(Debug, Clone, Copy)]
pub struct HealthConfig {
    pub stale_timeout_ms: u64,
    pub offline_timeout_ms: u64,
    pub min_healthy_score: f64,
}

impl Default for HealthConfig {
    fn default() -> Self {
        Self {
            stale_timeout_ms: 2_000,
            offline_timeout_ms: 5_000,
            min_healthy_score: 0.7,
        }
    }
}

/// Latest health snapshot for a single node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NodeHealth {
    pub node_id: u32,
    pub last_heartbeat_ms: u64,
    pub cpu_load: f64,
    pub battery_pct: f64,
    pub packet_loss: f64,
}

impl NodeHealth {
    /// Compute normalized liveness score in `[0.0, 1.0]`.
    ///
    /// A non-finite measurement is missing data and scores `0.0`. Finite values
    /// outside the normal interval are clamped before weighting.
    pub fn liveness_score(&self) -> f64 {
        if !self.measurements_are_finite() {
            return 0.0;
        }
        let cpu_ok = (1.0 - self.cpu_load.clamp(0.0, 1.0)) * 0.3;
        let bat_ok = (self.battery_pct.clamp(0.0, 100.0) / 100.0) * 0.4;
        let net_ok = (1.0 - self.packet_loss.clamp(0.0, 1.0)) * 0.3;
        (cpu_ok + bat_ok + net_ok).clamp(0.0, 1.0)
    }

    fn measurements_are_finite(&self) -> bool {
        self.cpu_load.is_finite() && self.battery_pct.is_finite() && self.packet_loss.is_finite()
    }
}

/// Tracks node heartbeats and evaluates fleet health status.
#[derive(Debug, Clone)]
pub struct HealthMonitor {
    config: HealthConfig,
    nodes: HashMap<u32, NodeHealth>,
}

/// Rejected health thresholds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HealthConfigError {
    TimeoutOrder,
    ScoreRange,
}

impl std::fmt::Display for HealthConfigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::TimeoutOrder => {
                write!(f, "stale_timeout_ms must be less than offline_timeout_ms")
            }
            Self::ScoreRange => {
                write!(f, "min_healthy_score must be finite and in 0.0..=1.0")
            }
        }
    }
}

impl HealthConfig {
    /// Accept only an ordering that can reach Critical and a score in range.
    pub fn validate(&self) -> Result<(), HealthConfigError> {
        if self.stale_timeout_ms >= self.offline_timeout_ms {
            return Err(HealthConfigError::TimeoutOrder);
        }
        if !self.min_healthy_score.is_finite() || !(0.0..=1.0).contains(&self.min_healthy_score) {
            return Err(HealthConfigError::ScoreRange);
        }
        Ok(())
    }
}

impl HealthMonitor {
    /// Create a monitor. Existing callers keep this path; invalid config panics.
    pub fn new(config: HealthConfig) -> Self {
        Self::try_new(config).expect("health configuration rejected")
    }

    /// Create a monitor from configuration that keeps every status reachable.
    pub fn try_new(config: HealthConfig) -> Result<Self, HealthConfigError> {
        config.validate()?;
        Ok(Self {
            config,
            nodes: HashMap::new(),
        })
    }

    /// Record a snapshot only when its heartbeat is newer than the stored one.
    ///
    /// An older import is ignored. An equal timestamp keeps the stored snapshot,
    /// so repeating the same record leaves the visible status unchanged.
    pub fn record(&mut self, snapshot: NodeHealth) {
        if let Some(stored) = self.nodes.get(&snapshot.node_id) {
            if snapshot.last_heartbeat_ms <= stored.last_heartbeat_ms {
                return;
            }
        }
        self.nodes.insert(snapshot.node_id, snapshot);
    }

    /// Import a snapshot using the receiver's time to exclude future observations.
    ///
    /// A current observation can replace a future-dated entry from a legacy import.
    pub fn record_at(&mut self, snapshot: NodeHealth, now_ms: u64) {
        if snapshot.last_heartbeat_ms > now_ms {
            return;
        }
        if self
            .nodes
            .get(&snapshot.node_id)
            .is_some_and(|node| node.last_heartbeat_ms > now_ms)
        {
            self.nodes.insert(snapshot.node_id, snapshot);
        } else {
            self.record(snapshot);
        }
    }

    /// Evaluate the current status of a node at `now_ms`.
    ///
    /// A non-finite measurement is not `Healthy`, including when
    /// `min_healthy_score` is zero.
    pub fn status(&self, node_id: u32, now_ms: u64) -> NodeStatus {
        let Some(node) = self.nodes.get(&node_id) else {
            return NodeStatus::Offline;
        };
        let Some(age) = now_ms.checked_sub(node.last_heartbeat_ms) else {
            return NodeStatus::Offline;
        };
        if age >= self.config.offline_timeout_ms {
            return NodeStatus::Offline;
        }
        if age >= self.config.stale_timeout_ms {
            return NodeStatus::Critical;
        }
        if !node.measurements_are_finite() {
            return NodeStatus::Degraded;
        }
        if node.liveness_score() >= self.config.min_healthy_score {
            NodeStatus::Healthy
        } else {
            NodeStatus::Degraded
        }
    }

    /// Return IDs of all nodes that are not `Healthy` at `now_ms`.
    pub fn unhealthy_nodes(&self, now_ms: u64) -> Vec<u32> {
        let mut ids: Vec<u32> = self
            .nodes
            .keys()
            .copied()
            .filter(|&id| self.status(id, now_ms) != NodeStatus::Healthy)
            .collect();
        ids.sort_unstable();
        ids
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(node_id: u32, hb: u64, cpu: f64, bat: f64, loss: f64) -> NodeHealth {
        NodeHealth {
            node_id,
            last_heartbeat_ms: hb,
            cpu_load: cpu,
            battery_pct: bat,
            packet_loss: loss,
        }
    }

    #[test]
    fn liveness_score_bounds() {
        let perfect = sample(1, 0, 0.0, 100.0, 0.0);
        assert!((perfect.liveness_score() - 1.0).abs() < 1e-9);
        let dead = sample(2, 0, 1.0, 0.0, 1.0);
        assert!(dead.liveness_score().abs() < 1e-9);
    }

    #[test]
    fn non_finite_measurement_scores_zero_and_stays_unhealthy() {
        let mut mon = HealthMonitor::try_new(HealthConfig {
            stale_timeout_ms: 2_000,
            offline_timeout_ms: 5_000,
            min_healthy_score: 0.0,
        })
        .unwrap();
        for node in [
            sample(1, 0, f64::NAN, 100.0, 0.0),
            sample(1, 0, 0.0, f64::NAN, 0.0),
            sample(1, 0, 0.0, 100.0, f64::NAN),
        ] {
            let score = node.liveness_score();
            assert!(score.is_finite());
            assert!(score.abs() < 1e-9);
            mon.record(node);
            assert_ne!(mon.status(1, 0), NodeStatus::Healthy);
        }
    }

    #[test]
    fn finite_measurements_outside_interval_still_clamp() {
        let high = sample(1, 0, 2.0, 150.0, 2.0);
        assert!((high.liveness_score() - 0.4).abs() < 1e-9);
        let low = sample(1, 0, -1.0, -50.0, -1.0);
        assert!((low.liveness_score() - 0.6).abs() < 1e-9);
    }

    #[test]
    fn status_transitions_by_age_and_score() {
        let mut mon = HealthMonitor::new(HealthConfig::default());
        mon.record(sample(1, 1_000, 0.1, 90.0, 0.0));
        mon.record(sample(2, 1_000, 0.9, 20.0, 0.5));
        assert_eq!(mon.status(1, 1_500), NodeStatus::Healthy);
        assert_eq!(mon.status(2, 1_500), NodeStatus::Degraded);
        assert_eq!(mon.status(1, 3_500), NodeStatus::Critical);
        assert_eq!(mon.status(1, 6_500), NodeStatus::Offline);
        assert_eq!(mon.status(99, 1_500), NodeStatus::Offline);
    }

    #[test]
    fn observation_is_unavailable_before_its_timestamp() {
        let mut mon = HealthMonitor::new(HealthConfig::default());
        mon.record(sample(1, 101, 0.0, 100.0, 0.0));
        assert_eq!(mon.status(1, 100), NodeStatus::Offline);
        assert_eq!(mon.status(1, 101), NodeStatus::Healthy);
    }

    #[test]
    fn receiver_time_keeps_skewed_imports_from_blocking_current_readings() {
        let mut mon = HealthMonitor::new(HealthConfig::default());
        mon.record_at(sample(1, 101, 0.0, 100.0, 0.0), 100);
        assert_eq!(mon.status(1, 100), NodeStatus::Offline);
        mon.record_at(sample(1, 100, 1.0, 0.0, 1.0), 100);
        assert_eq!(mon.status(1, 100), NodeStatus::Degraded);
    }

    #[test]
    fn receiver_time_repairs_a_legacy_import_and_preserves_newer_valid_data() {
        let mut mon = HealthMonitor::new(HealthConfig::default());
        mon.record(sample(1, 101, 0.0, 100.0, 0.0));
        mon.record_at(sample(1, 100, 1.0, 0.0, 1.0), 100);
        assert_eq!(mon.status(1, 100), NodeStatus::Degraded);
        mon.record_at(sample(1, 99, 0.0, 100.0, 0.0), 101);
        assert_eq!(mon.status(1, 101), NodeStatus::Degraded);
    }

    #[test]
    fn unhealthy_nodes_sorted() {
        let mut mon = HealthMonitor::new(HealthConfig::default());
        mon.record(sample(10, 1_000, 0.1, 90.0, 0.0));
        mon.record(sample(5, 1_000, 0.9, 10.0, 0.8));
        mon.record(sample(2, 0, 0.1, 90.0, 0.0));
        assert_eq!(mon.unhealthy_nodes(2_500), vec![2, 5]);
    }

    fn cfg(stale: u64, offline: u64, score: f64) -> HealthConfig {
        HealthConfig {
            stale_timeout_ms: stale,
            offline_timeout_ms: offline,
            min_healthy_score: score,
        }
    }

    #[test]
    fn rejects_reversed_or_equal_timeouts() {
        assert_eq!(
            HealthMonitor::try_new(cfg(5_000, 2_000, 0.7)).unwrap_err(),
            HealthConfigError::TimeoutOrder
        );
        assert_eq!(
            HealthMonitor::try_new(cfg(5_000, 5_000, 0.7)).unwrap_err(),
            HealthConfigError::TimeoutOrder
        );
    }

    #[test]
    fn rejects_non_finite_or_out_of_range_score() {
        for score in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -0.1, 1.1] {
            assert_eq!(
                HealthMonitor::try_new(cfg(2_000, 5_000, score)).unwrap_err(),
                HealthConfigError::ScoreRange
            );
        }
    }

    #[test]
    fn late_record_keeps_status_at_a_fixed_query_time() {
        let mut mon = HealthMonitor::new(HealthConfig::default());
        mon.record(sample(1, 10_000, 0.1, 90.0, 0.0));
        let before = mon.status(1, 10_001);
        assert_eq!(before, NodeStatus::Healthy);
        mon.record(sample(1, 1, 0.1, 90.0, 0.0));
        assert_eq!(mon.status(1, 10_001), before);
        mon.record(sample(1, 10_000, 0.1, 90.0, 0.0));
        assert_eq!(mon.status(1, 10_001), before);
        mon.record(sample(1, 10_500, 0.9, 10.0, 0.8));
        assert_eq!(mon.status(1, 10_501), NodeStatus::Degraded);
        mon.record(sample(2, 10_500, 0.1, 90.0, 0.0));
        assert_eq!(mon.status(2, 10_501), NodeStatus::Healthy);
        assert_eq!(mon.status(1, 10_501), NodeStatus::Degraded);
    }

    #[test]
    fn default_config_keeps_documented_statuses_reachable() {
        let mut mon = HealthMonitor::try_new(HealthConfig::default()).unwrap();
        mon.record(sample(1, 1_000, 0.1, 90.0, 0.0));
        assert_eq!(mon.status(1, 1_500), NodeStatus::Healthy);
        assert_eq!(mon.status(1, 3_500), NodeStatus::Critical);
        assert_eq!(mon.status(1, 6_500), NodeStatus::Offline);
    }
}
