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

/// Bandwidth budget and queue capacity settings for mesh congestion control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CongestionConfig {
    pub bandwidth_bytes_per_sec: u64,
    pub burst_bytes: usize,
    pub max_total_bytes: usize,
    pub class_packet_caps: [usize; 4],
}

impl Default for CongestionConfig {
    fn default() -> Self {
        Self {
            bandwidth_bytes_per_sec: 128_000,
            burst_bytes: 16_384,
            max_total_bytes: 65_536,
            class_packet_caps: [64, 64, 128, 32],
        }
    }
}

impl CongestionConfig {
    /// Validates non-zero bandwidth, burst, buffer, and per-class queue caps.
    pub fn validate(&self) -> Result<(), CongestionError> {
        if self.bandwidth_bytes_per_sec == 0
            || self.burst_bytes == 0
            || self.max_total_bytes == 0
            || self.class_packet_caps.contains(&0)
        {
            return Err(CongestionError::InvalidConfig);
        }
        Ok(())
    }
}
