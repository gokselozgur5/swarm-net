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

    /// Append an event, evicting the oldest entry if at capacity.
    pub fn record(
        &mut self,
        timestamp_s: f64,
        severity: EventSeverity,
        tag: impl Into<String>,
        message: impl Into<String>,
    ) -> Result<u64, FlightEventLogError> {
        if !timestamp_s.is_finite() {
            return Err(FlightEventLogError::InvalidTimestamp);
        }
        if self.entries.len() == self.capacity {
            self.entries.pop_front();
            self.evicted_count += 1;
        }
        let seq_id = self.next_seq;
        self.next_seq += 1;
        self.entries.push_back(FlightEvent {
            seq_id,
            timestamp_s,
            severity,
            tag: tag.into(),
            message: message.into(),
        });
        Ok(seq_id)
    }

    /// Return entries matching at least `min_severity`.
    pub fn query_min_severity(&self, min_severity: EventSeverity) -> Vec<&FlightEvent> {
        self.entries
            .iter()
            .filter(|e| e.severity >= min_severity)
            .collect()
    }

    /// Return total number of currently retained entries.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Return true when no entries are stored.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Return total number of evicted entries.
    pub fn evicted_count(&self) -> u64 {
        self.evicted_count
    }
}
