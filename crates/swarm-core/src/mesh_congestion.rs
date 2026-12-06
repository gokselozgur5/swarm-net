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

impl MeshCongestionQueue {
    /// Advances the token bucket by `dt_ms` milliseconds up to `burst_bytes`.
    pub fn refill(&mut self, dt_ms: u64) {
        let added = (self.config.bandwidth_bytes_per_sec as u128) * (dt_ms as u128);
        let max_tokens = (self.config.burst_bytes as u128) * 1000;
        self.token_millibytes = self.token_millibytes.saturating_add(added).min(max_tokens);
    }

    /// Returns currently available whole-byte transmit budget.
    pub fn available_budget_bytes(&self) -> usize {
        (self.token_millibytes / 1000) as usize
    }

    /// Returns total bytes currently buffered across all traffic classes.
    pub const fn queued_bytes(&self) -> usize {
        self.queued_bytes
    }

    /// Returns the number of queued packets in a single traffic class.
    pub fn queued_packets(&self, class: TrafficClass) -> usize {
        self.queues[class.index()].len()
    }

    /// Returns deterministic per-class admission, dispatch, and drop statistics.
    pub const fn stats(&self) -> &DropStats {
        &self.stats
    }

    fn record_drop(&mut self, class: TrafficClass, bytes: usize, preempted: bool) {
        let entry = &mut self.stats.per_class[class.index()];
        entry.dropped_packets += 1;
        entry.dropped_bytes += bytes as u64;
        if preempted {
            entry.preempted_packets += 1;
        }
    }

    fn shed_one_lower(&mut self, incoming: TrafficClass) -> bool {
        for idx in (incoming.index() + 1..TrafficClass::ALL.len()).rev() {
            if let Some(victim) = self.queues[idx].pop_front() {
                self.queued_bytes -= victim.bytes;
                self.record_drop(victim.class, victim.bytes, true);
                return true;
            }
        }
        false
    }
}

impl MeshCongestionQueue {
    /// Admits a packet under QoS class caps and byte budget, preempting lower tiers if needed.
    pub fn enqueue(&mut self, packet: MeshPacket) -> Result<EnqueueOutcome, CongestionError> {
        if packet.bytes == 0 {
            return Err(CongestionError::InvalidPacket);
        }
        if packet.bytes > self.config.burst_bytes || packet.bytes > self.config.max_total_bytes {
            self.record_drop(packet.class, packet.bytes, false);
            return Ok(EnqueueOutcome::Dropped {
                reason: DropReason::PacketExceedsBudget,
            });
        }
        let idx = packet.class.index();
        if self.queues[idx].len() >= self.config.class_packet_caps[idx] {
            self.record_drop(packet.class, packet.bytes, false);
            return Ok(EnqueueOutcome::Dropped {
                reason: DropReason::ClassCapReached,
            });
        }
        let sheddable: usize = self.queues[idx + 1..]
            .iter()
            .flatten()
            .map(|p| p.bytes)
            .sum();
        if self.queued_bytes.saturating_sub(sheddable) + packet.bytes > self.config.max_total_bytes
        {
            self.record_drop(packet.class, packet.bytes, false);
            return Ok(EnqueueOutcome::Dropped {
                reason: DropReason::QueueFull,
            });
        }
        let mut preempted = 0;
        while self.queued_bytes + packet.bytes > self.config.max_total_bytes {
            if !self.shed_one_lower(packet.class) {
                break;
            }
            preempted += 1;
        }
        self.queued_bytes += packet.bytes;
        let entry = &mut self.stats.per_class[idx];
        entry.admitted_packets += 1;
        entry.admitted_bytes += packet.bytes as u64;
        self.queues[idx].push_back(packet);
        Ok(EnqueueOutcome::Admitted { preempted })
    }
}

impl MeshCongestionQueue {
    /// Refills bandwidth budget for `dt_ms` and drains packets in strict priority order.
    pub fn dispatch(&mut self, dt_ms: u64) -> Vec<MeshPacket> {
        self.refill(dt_ms);
        let mut out = Vec::new();
        for class in TrafficClass::ALL {
            let idx = class.index();
            while let Some(front) = self.queues[idx].front().copied() {
                let cost = (front.bytes as u128) * 1000;
                if self.token_millibytes < cost {
                    return out;
                }
                self.queues[idx].pop_front();
                self.token_millibytes -= cost;
                self.queued_bytes -= front.bytes;
                let entry = &mut self.stats.per_class[idx];
                entry.dispatched_packets += 1;
                entry.dispatched_bytes += front.bytes as u64;
                out.push(front);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pkt(seq: u64, class: TrafficClass, bytes: usize) -> MeshPacket {
        MeshPacket {
            seq,
            src_id: 1,
            class,
            bytes,
            enqueued_ms: seq * 10,
        }
    }

    #[test]
    fn validates_config_bounds() {
        let base = CongestionConfig::default();
        assert_eq!(base.validate(), Ok(()));
        assert_eq!(
            CongestionConfig {
                bandwidth_bytes_per_sec: 0,
                ..base
            }
            .validate(),
            Err(CongestionError::InvalidConfig)
        );
        assert_eq!(
            CongestionConfig {
                burst_bytes: 0,
                ..base
            }
            .validate(),
            Err(CongestionError::InvalidConfig)
        );
        assert_eq!(
            CongestionConfig {
                max_total_bytes: 0,
                ..base
            }
            .validate(),
            Err(CongestionError::InvalidConfig)
        );
        assert_eq!(
            CongestionConfig {
                class_packet_caps: [4, 4, 0, 4],
                ..base
            }
            .validate(),
            Err(CongestionError::InvalidConfig)
        );
    }

    #[test]
    fn rejects_zero_or_oversized_packets() {
        let cfg = CongestionConfig {
            burst_bytes: 200,
            max_total_bytes: 400,
            ..Default::default()
        };
        let mut q = MeshCongestionQueue::new(cfg).unwrap();
        assert_eq!(
            q.enqueue(pkt(1, TrafficClass::Control, 0)),
            Err(CongestionError::InvalidPacket)
        );
        assert_eq!(
            q.enqueue(pkt(2, TrafficClass::Video, 250)),
            Ok(EnqueueOutcome::Dropped {
                reason: DropReason::PacketExceedsBudget
            })
        );
        assert_eq!(q.stats().for_class(TrafficClass::Video).dropped_packets, 1);
        assert_eq!(q.stats().for_class(TrafficClass::Video).dropped_bytes, 250);
    }

    #[test]
    fn dispatches_strict_priority_under_bandwidth_budget() {
        let cfg = CongestionConfig {
            bandwidth_bytes_per_sec: 1000,
            burst_bytes: 150,
            max_total_bytes: 1024,
            class_packet_caps: [8; 4],
        };
        let mut q = MeshCongestionQueue::new(cfg).unwrap();
        for (seq, cls, sz) in [
            (1, TrafficClass::Video, 100),
            (2, TrafficClass::Telemetry, 50),
            (3, TrafficClass::Control, 60),
            (4, TrafficClass::Heartbeat, 40),
        ] {
            assert_eq!(
                q.enqueue(pkt(seq, cls, sz)),
                Ok(EnqueueOutcome::Admitted { preempted: 0 })
            );
        }
        let first: Vec<u64> = q.dispatch(0).into_iter().map(|p| p.seq).collect();
        assert_eq!(first, vec![4, 3, 2]);
        assert_eq!(q.available_budget_bytes(), 0);
        assert!(q.dispatch(50).is_empty());
        let second: Vec<u64> = q.dispatch(50).into_iter().map(|p| p.seq).collect();
        assert_eq!(second, vec![1]);
        assert_eq!(q.stats().total_dispatched_bytes(), 250);
        assert_eq!(q.queued_bytes(), 0);
    }

    #[test]
    fn preempts_lower_priority_and_tracks_drop_stats() {
        let cfg = CongestionConfig {
            bandwidth_bytes_per_sec: 1000,
            burst_bytes: 200,
            max_total_bytes: 200,
            class_packet_caps: [4, 4, 4, 1],
        };
        let mut q = MeshCongestionQueue::new(cfg).unwrap();
        assert_eq!(
            q.enqueue(pkt(1, TrafficClass::Video, 100)),
            Ok(EnqueueOutcome::Admitted { preempted: 0 })
        );
        assert_eq!(
            q.enqueue(pkt(2, TrafficClass::Video, 100)),
            Ok(EnqueueOutcome::Dropped {
                reason: DropReason::ClassCapReached
            })
        );
        assert_eq!(
            q.enqueue(pkt(3, TrafficClass::Telemetry, 100)),
            Ok(EnqueueOutcome::Admitted { preempted: 0 })
        );
        assert_eq!(
            q.enqueue(pkt(4, TrafficClass::Heartbeat, 120)),
            Ok(EnqueueOutcome::Admitted { preempted: 2 })
        );
        assert_eq!(
            q.enqueue(pkt(5, TrafficClass::Control, 100)),
            Ok(EnqueueOutcome::Dropped {
                reason: DropReason::QueueFull
            })
        );
        assert_eq!(q.queued_bytes(), 120);
        assert_eq!(q.queued_packets(TrafficClass::Heartbeat), 1);
        assert_eq!(q.stats().for_class(TrafficClass::Video).dropped_packets, 2);
        assert_eq!(
            q.stats().for_class(TrafficClass::Video).preempted_packets,
            1
        );
        assert_eq!(
            q.stats()
                .for_class(TrafficClass::Telemetry)
                .preempted_packets,
            1
        );
        assert_eq!(q.stats().total_dropped_packets(), 4);
        assert_eq!(q.stats().total_dropped_bytes(), 400);
    }
}
