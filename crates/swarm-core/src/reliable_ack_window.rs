//! Sliding-window ARQ acknowledgement, timeout retransmit queue, and duplicate-seq filter.

use std::collections::{BTreeMap, HashSet};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AckWindowError {
    ZeroWindow,
    NonPositiveTimeout,
    WindowFull,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PendingPacket {
    pub seq: u64,
    pub payload_id: u64,
    pub sent_at_ms: i64,
    pub retries: u32,
}

#[derive(Debug, Clone)]
pub struct ReliableAckWindow {
    window_size: usize,
    timeout_ms: i64,
    next_seq: u64,
    in_flight: BTreeMap<u64, PendingPacket>,
    seen_rx: HashSet<u64>,
}

impl ReliableAckWindow {
    pub fn new(window_size: usize, timeout_ms: i64) -> Result<Self, AckWindowError> {
        if window_size == 0 {
            return Err(AckWindowError::ZeroWindow);
        }
        if timeout_ms <= 0 {
            return Err(AckWindowError::NonPositiveTimeout);
        }
        Ok(Self {
            window_size,
            timeout_ms,
            next_seq: 0,
            in_flight: BTreeMap::new(),
            seen_rx: HashSet::new(),
        })
    }

    pub fn in_flight_len(&self) -> usize {
        self.in_flight.len()
    }
}
