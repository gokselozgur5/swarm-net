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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_zero_capacity_and_nan_timestamp() {
        assert_eq!(
            FlightEventLog::new(0).unwrap_err(),
            FlightEventLogError::ZeroCapacity
        );
        let mut log = FlightEventLog::new(2).unwrap();
        assert_eq!(
            log.record(f64::NAN, EventSeverity::Info, "nav", "bad")
                .unwrap_err(),
            FlightEventLogError::InvalidTimestamp
        );
    }

    #[test]
    fn evicts_oldest_and_filters_by_min_severity() {
        let mut log = FlightEventLog::new(2).unwrap();
        assert_eq!(
            log.record(1.0, EventSeverity::Info, "nav", "ok").unwrap(),
            1
        );
        assert_eq!(
            log.record(2.0, EventSeverity::Warn, "bat", "low").unwrap(),
            2
        );
        assert_eq!(
            log.record(3.0, EventSeverity::Critical, "esc", "fault")
                .unwrap(),
            3
        );
        assert_eq!(log.len(), 2);
        assert_eq!(log.evicted_count(), 1);
        let errs = log.query_min_severity(EventSeverity::Error);
        assert_eq!(errs.len(), 1);
        assert_eq!(errs[0].seq_id, 3);
    }
}
