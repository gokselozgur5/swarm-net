//! Bounded-capacity severity-tagged flight event journal.

use std::collections::VecDeque;

/// Severity level for a flight event.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum EventSeverity {
    Info,
    Warn,
    Error,
    Critical,
}

/// Structured flight event entry.
#[derive(Debug, Clone, PartialEq)]
pub struct FlightEvent {
    pub seq_id: u64,
    pub timestamp_s: f64,
    pub severity: EventSeverity,
    pub tag: String,
    pub message: String,
}

/// Errors returned by [`FlightEventLog`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightEventLogError {
    ZeroCapacity,
    InvalidTimestamp,
}

/// Bounded FIFO journal with monotonic sequence numbering.
#[derive(Debug, Clone)]
pub struct FlightEventLog {
    capacity: usize,
    next_seq: u64,
    evicted_count: u64,
    entries: VecDeque<FlightEvent>,
}

impl FlightEventLog {
    /// Create a new journal with a positive capacity.
    pub fn new(capacity: usize) -> Result<Self, FlightEventLogError> {
        if capacity == 0 {
            return Err(FlightEventLogError::ZeroCapacity);
        }
        Ok(Self {
            capacity,
            next_seq: 1,
            evicted_count: 0,
            entries: VecDeque::with_capacity(capacity),
        })
    }
}
