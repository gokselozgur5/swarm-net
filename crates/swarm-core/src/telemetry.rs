//! Swarm telemetry snapshot and failover metrics.

/// Point-in-time health and load snapshot for the swarm.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TelemetrySnapshot {
    pub active_nodes: usize,
    pub degraded_nodes: usize,
    pub total_heartbeats: u64,
    pub total_failovers: u64,
}

/// Reason recorded when a node triggers a failover.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FailoverReason {
    HeartbeatTimeout,
    LinkDegraded,
    ManualOverride,
}

/// Immutable record of a single failover transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FailoverEvent {
    pub node_id: u32,
    pub reason: FailoverReason,
    pub timestamp_ms: u64,
}
