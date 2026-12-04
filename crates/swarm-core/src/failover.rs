//! Predictive failover analysis for battery, RSSI, and packet-loss trends.

use std::collections::VecDeque;

/// A single telemetry sample for predictive failover evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HealthSample {
    pub timestamp_s: f64,
    pub battery_pct: f64,
    pub rssi_dbm: f64,
    pub packet_loss_pct: f64,
}

/// Thresholds and window configuration for predictive failover.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FailoverConfig {
    pub window_size: usize,
    pub min_battery_pct: f64,
    pub min_rssi_dbm: f64,
    pub max_packet_loss_pct: f64,
    pub horizon_s: f64,
}

impl Default for FailoverConfig {
    fn default() -> Self {
        Self {
            window_size: 8,
            min_battery_pct: 15.0,
            min_rssi_dbm: -85.0,
            max_packet_loss_pct: 25.0,
            horizon_s: 30.0,
        }
    }
}

/// Predicted risk level for a monitored node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RiskLevel {
    Nominal,
    Degrading,
    Critical,
}

/// Output of predictive trend evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FailoverPrediction {
    pub risk: RiskLevel,
    pub should_failover: bool,
    pub battery_slope_per_s: f64,
    pub rssi_slope_per_s: f64,
    pub packet_loss_slope_per_s: f64,
}
