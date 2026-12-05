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

/// Telemetry sample submitted to the blackbox flight recorder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlightSample {
    pub timestamp_s: f64,
    pub agent_id: u32,
    pub severity: FrameSeverity,
    pub fault_code: u16,
    pub position: [f64; 3],
    pub velocity: [f64; 3],
}

impl FlightSample {
    /// Returns true when the sample carries a fault-level severity.
    pub fn is_fault(&self) -> bool {
        self.severity == FrameSeverity::Fault
    }
}

/// Sequence-numbered telemetry frame stored inside the ring buffer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecordedFrame {
    pub seq: u64,
    pub sample: FlightSample,
}

/// Lifecycle state of the blackbox trigger state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecorderState {
    Armed,
    PostTrigger { fault_seq: u64, remaining: usize },
    Frozen { fault_seq: u64 },
}
