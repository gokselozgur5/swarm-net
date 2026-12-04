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

/// Aggregates swarm heartbeats and failover metrics.
#[derive(Debug, Default)]
pub struct TelemetryRecorder {
    snapshot: TelemetrySnapshot,
    failovers: Vec<FailoverEvent>,
}

impl TelemetryRecorder {
    pub fn new(active_nodes: usize) -> Self {
        Self {
            snapshot: TelemetrySnapshot {
                active_nodes,
                ..TelemetrySnapshot::default()
            },
            failovers: Vec::new(),
        }
    }

    pub fn record_heartbeat(&mut self, degraded_nodes: usize) {
        self.snapshot.degraded_nodes = degraded_nodes;
        self.snapshot.total_heartbeats += 1;
    }

    pub fn record_failover(&mut self, node_id: u32, reason: FailoverReason, timestamp_ms: u64) {
        self.snapshot.total_failovers += 1;
        if self.snapshot.active_nodes > 0 {
            self.snapshot.active_nodes -= 1;
        }
        self.failovers.push(FailoverEvent {
            node_id,
            reason,
            timestamp_ms,
        });
    }

    pub fn snapshot(&self) -> TelemetrySnapshot {
        self.snapshot
    }

    pub fn failovers(&self) -> &[FailoverEvent] {
        &self.failovers
    }

    pub fn failover_rate(&self) -> f64 {
        if self.snapshot.total_heartbeats == 0 {
            return 0.0;
        }
        self.snapshot.total_failovers as f64 / self.snapshot.total_heartbeats as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snapshot_tracks_heartbeats_and_degraded_nodes() {
        let mut recorder = TelemetryRecorder::new(5);
        recorder.record_heartbeat(1);
        recorder.record_heartbeat(2);

        let snap = recorder.snapshot();
        assert_eq!(snap.active_nodes, 5);
        assert_eq!(snap.degraded_nodes, 2);
        assert_eq!(snap.total_heartbeats, 2);
        assert_eq!(snap.total_failovers, 0);
    }

    #[test]
    fn failover_records_event_and_updates_rate() {
        let mut recorder = TelemetryRecorder::new(3);
        assert_eq!(recorder.failover_rate(), 0.0);

        recorder.record_heartbeat(0);
        recorder.record_heartbeat(1);
        recorder.record_failover(7, FailoverReason::HeartbeatTimeout, 1200);

        let snap = recorder.snapshot();
        assert_eq!(snap.active_nodes, 2);
        assert_eq!(snap.total_failovers, 1);
        assert!((recorder.failover_rate() - 0.5).abs() < f64::EPSILON);
        assert_eq!(recorder.failovers().len(), 1);
        assert_eq!(recorder.failovers()[0].node_id, 7);
    }
}
