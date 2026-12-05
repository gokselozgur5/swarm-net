//! Real-time mission KPI and SLA aggregator for swarm telemetry.

use std::collections::VecDeque;

/// Errors returned by KPI configuration, sample validation, or aggregation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KpiError {
    InvalidConfig,
    InvalidSample,
    EmptyWindow,
}

/// Overall SLA compliance classification derived from the 0-100 SLA score.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SlaTier {
    Breached,
    Degraded,
    Compliant,
    Optimal,
}

/// Individual mission metrics tracked against SLA thresholds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlaMetric {
    PacketLoss,
    EnergyEfficiency,
    FormationError,
    CompletionRate,
    OverallSlaScore,
}

/// Relative weights for combining the four mission KPI components.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KpiWeights {
    pub packet_loss: f64,
    pub energy_efficiency: f64,
    pub formation_error: f64,
    pub completion_rate: f64,
}

impl Default for KpiWeights {
    fn default() -> Self {
        Self {
            packet_loss: 0.25,
            energy_efficiency: 0.25,
            formation_error: 0.25,
            completion_rate: 0.25,
        }
    }
}
