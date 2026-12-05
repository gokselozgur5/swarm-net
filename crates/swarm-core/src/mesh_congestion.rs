//! Deterministic swarm mesh congestion controller and priority QoS dropper.

/// Errors returned by congestion configuration and queue operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CongestionError {
    InvalidConfig,
    InvalidPacket,
}

/// Strict QoS traffic tiers ordered from highest to lowest priority.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum TrafficClass {
    Heartbeat = 0,
    Control = 1,
    Telemetry = 2,
    Video = 3,
}

impl TrafficClass {
    /// All traffic classes in strict descending priority order.
    pub const ALL: [Self; 4] = [Self::Heartbeat, Self::Control, Self::Telemetry, Self::Video];

    /// Zero-based array index corresponding to this traffic class.
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// Deterministic mesh packet descriptor queued for QoS scheduling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MeshPacket {
    pub seq: u64,
    pub src_id: u32,
    pub class: TrafficClass,
    pub bytes: usize,
    pub enqueued_ms: u64,
}
