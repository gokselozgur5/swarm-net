//! Deterministic swarm mesh congestion controller and priority QoS dropper.

use std::collections::VecDeque;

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

/// Deterministic admission, dispatch, and drop counters for one traffic class.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ClassStats {
    pub admitted_packets: u64,
    pub admitted_bytes: u64,
    pub dispatched_packets: u64,
    pub dispatched_bytes: u64,
    pub dropped_packets: u64,
    pub dropped_bytes: u64,
    pub preempted_packets: u64,
}

/// Aggregate per-class congestion and QoS drop statistics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DropStats {
    pub per_class: [ClassStats; 4],
}

impl DropStats {
    /// Returns immutable counters for the requested traffic class.
    pub const fn for_class(&self, class: TrafficClass) -> &ClassStats {
        &self.per_class[class.index()]
    }

    /// Returns total dropped packets across all traffic classes.
    pub fn total_dropped_packets(&self) -> u64 {
        self.per_class.iter().map(|s| s.dropped_packets).sum()
    }

    /// Returns total dropped bytes across all traffic classes.
    pub fn total_dropped_bytes(&self) -> u64 {
        self.per_class.iter().map(|s| s.dropped_bytes).sum()
    }

    /// Returns total dispatched bytes across all traffic classes.
    pub fn total_dispatched_bytes(&self) -> u64 {
        self.per_class.iter().map(|s| s.dispatched_bytes).sum()
    }
}

/// Reason a mesh packet was dropped by the QoS admission policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DropReason {
    PacketExceedsBudget,
    ClassCapReached,
    QueueFull,
}

/// Result of attempting to enqueue a mesh packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnqueueOutcome {
    Admitted { preempted: usize },
    Dropped { reason: DropReason },
}

/// Priority QoS queue and token-bucket bandwidth regulator for swarm mesh links.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MeshCongestionQueue {
    config: CongestionConfig,
    queues: [VecDeque<MeshPacket>; 4],
    queued_bytes: usize,
    token_millibytes: u128,
    stats: DropStats,
}

impl MeshCongestionQueue {
    /// Creates a new congestion queue with a full initial burst budget.
    pub fn new(config: CongestionConfig) -> Result<Self, CongestionError> {
        config.validate()?;
        Ok(Self {
            token_millibytes: (config.burst_bytes as u128) * 1000,
            config,
            queues: std::array::from_fn(|_| VecDeque::new()),
            queued_bytes: 0,
            stats: DropStats::default(),
        })
    }
}
