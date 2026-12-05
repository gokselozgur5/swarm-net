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

/// Chronological snapshot exported from the blackbox ring buffer.
#[derive(Debug, Clone, PartialEq)]
pub struct BlackboxWindow {
    pub frames: Vec<RecordedFrame>,
    pub fault_seq: Option<u64>,
    pub fault_index: Option<usize>,
    pub dropped_frames: u64,
}

impl BlackboxWindow {
    /// Returns chronological frames captured strictly before the triggering fault.
    pub fn pre_fault(&self) -> &[RecordedFrame] {
        match self.fault_index {
            Some(idx) => &self.frames[..idx],
            None => &self.frames,
        }
    }

    /// Returns the triggering fault frame when present in the window.
    pub fn fault_frame(&self) -> Option<&RecordedFrame> {
        self.fault_index.and_then(|idx| self.frames.get(idx))
    }

    /// Returns chronological frames captured strictly after the triggering fault.
    pub fn post_fault(&self) -> &[RecordedFrame] {
        match self.fault_index {
            Some(idx) if idx + 1 < self.frames.len() => &self.frames[idx + 1..],
            _ => &[],
        }
    }

    /// Returns the total number of frames in the exported window.
    pub fn len(&self) -> usize {
        self.frames.len()
    }

    /// Returns true when the exported window contains no frames.
    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }
}
