//! Fixed-capacity ring-buffer blackbox flight recorder with freeze-on-fault trigger.

/// Errors returned by flight recorder configuration, ingestion, and triggering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightRecorderError {
    InvalidCapacity,
    InvalidPostTriggerWindow,
    InvalidTimestamp,
    NonMonotonicTimestamp,
    RecorderFrozen,
    NoFramesToFreeze,
}

/// Severity classification attached to each blackbox telemetry frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum FrameSeverity {
    Telemetry,
    Warning,
    Fault,
}

/// Configuration for the fixed-capacity blackbox ring buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecorderConfig {
    pub capacity: usize,
    pub post_trigger_frames: usize,
    pub enforce_monotonic_ts: bool,
}

impl Default for RecorderConfig {
    fn default() -> Self {
        Self { capacity: 256, post_trigger_frames: 32, enforce_monotonic_ts: true }
    }
}

impl RecorderConfig {
    /// Validates non-zero buffer capacity and bounded post-trigger window size.
    pub fn validate(&self) -> Result<(), FlightRecorderError> {
        if self.capacity == 0 {
            return Err(FlightRecorderError::InvalidCapacity);
        }
        if self.post_trigger_frames >= self.capacity {
            return Err(FlightRecorderError::InvalidPostTriggerWindow);
        }
        Ok(())
    }
}
