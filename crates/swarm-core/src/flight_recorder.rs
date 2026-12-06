//! Fixed-capacity ring-buffer blackbox flight recorder with freeze-on-fault trigger.

use std::fmt;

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

impl fmt::Display for FlightRecorderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidCapacity => write!(f, "recorder capacity must be greater than zero"),
            Self::InvalidPostTriggerWindow => {
                write!(f, "post-trigger window must be smaller than capacity")
            }
            Self::InvalidTimestamp => write!(f, "sample timestamp must be finite and non-negative"),
            Self::NonMonotonicTimestamp => write!(f, "sample timestamp must not move backward"),
            Self::RecorderFrozen => write!(f, "flight recorder is frozen"),
            Self::NoFramesToFreeze => write!(f, "flight recorder has no frames to freeze"),
        }
    }
}

impl std::error::Error for FlightRecorderError {}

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
        Self {
            capacity: 256,
            post_trigger_frames: 32,
            enforce_monotonic_ts: true,
        }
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
            Some(idx) if idx < self.frames.len() => &self.frames[..idx],
            Some(_) => &[],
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
            Some(idx) if idx < self.frames.len() => &self.frames[idx.saturating_add(1)..],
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

/// Pre-allocated fixed-capacity ring-buffer blackbox flight recorder.
#[derive(Debug, Clone)]
pub struct FlightRecorder {
    config: RecorderConfig,
    slots: Vec<Option<RecordedFrame>>,
    head: usize,
    len: usize,
    next_seq: u64,
    dropped_frames: u64,
    last_timestamp_s: Option<f64>,
    state: RecorderState,
}

impl FlightRecorder {
    /// Creates a new armed flight recorder after validating configuration bounds.
    pub fn new(config: RecorderConfig) -> Result<Self, FlightRecorderError> {
        config.validate()?;
        Ok(Self {
            config,
            slots: vec![None; config.capacity],
            head: 0,
            len: 0,
            next_seq: 0,
            dropped_frames: 0,
            last_timestamp_s: None,
            state: RecorderState::Armed,
        })
    }

    pub fn capacity(&self) -> usize {
        self.config.capacity
    }
    pub fn len(&self) -> usize {
        self.len
    }
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    pub fn state(&self) -> RecorderState {
        self.state
    }
    pub fn is_frozen(&self) -> bool {
        matches!(self.state, RecorderState::Frozen { .. })
    }
    pub fn dropped_frames(&self) -> u64 {
        self.dropped_frames
    }

    /// Returns the most recently recorded frame, if any.
    pub fn latest(&self) -> Option<&RecordedFrame> {
        if self.len == 0 {
            None
        } else {
            let idx = (self.head + self.len - 1) % self.config.capacity;
            self.slots[idx].as_ref()
        }
    }
}

impl FlightRecorder {
    fn push_slot(&mut self, frame: RecordedFrame) {
        let cap = self.config.capacity;
        if self.len < cap {
            self.slots[(self.head + self.len) % cap] = Some(frame);
            self.len += 1;
        } else {
            self.slots[self.head] = Some(frame);
            self.head = (self.head + 1) % cap;
            self.dropped_frames += 1;
        }
    }

    fn next_fault_state(&self, fault_seq: u64) -> RecorderState {
        if self.config.post_trigger_frames == 0 {
            RecorderState::Frozen { fault_seq }
        } else {
            RecorderState::PostTrigger {
                fault_seq,
                remaining: self.config.post_trigger_frames,
            }
        }
    }

    /// Appends a sample to the ring buffer and advances the freeze-on-fault state machine.
    pub fn record(&mut self, sample: FlightSample) -> Result<RecorderState, FlightRecorderError> {
        if self.is_frozen() {
            return Err(FlightRecorderError::RecorderFrozen);
        }
        if !sample.timestamp_s.is_finite() || sample.timestamp_s < 0.0 {
            return Err(FlightRecorderError::InvalidTimestamp);
        }
        if self.config.enforce_monotonic_ts
            && self
                .last_timestamp_s
                .is_some_and(|p| sample.timestamp_s < p)
        {
            return Err(FlightRecorderError::NonMonotonicTimestamp);
        }
        let seq = self.next_seq;
        self.next_seq += 1;
        self.last_timestamp_s = Some(sample.timestamp_s);
        self.push_slot(RecordedFrame { seq, sample });
        self.state = match self.state {
            RecorderState::Armed if sample.is_fault() => self.next_fault_state(seq),
            RecorderState::PostTrigger {
                fault_seq,
                remaining,
            } if remaining <= 1 => RecorderState::Frozen { fault_seq },
            RecorderState::PostTrigger {
                fault_seq,
                remaining,
            } => RecorderState::PostTrigger {
                fault_seq,
                remaining: remaining - 1,
            },
            other => other,
        };
        Ok(self.state)
    }
}

impl FlightRecorder {
    /// Latches a fault trigger on the most recent buffered frame if armed.
    pub fn trigger_fault(&mut self) -> Result<RecorderState, FlightRecorderError> {
        match self.state {
            RecorderState::Frozen { .. } => Err(FlightRecorderError::RecorderFrozen),
            RecorderState::PostTrigger { .. } => Ok(self.state),
            RecorderState::Armed => {
                let latest_seq = self
                    .latest()
                    .ok_or(FlightRecorderError::NoFramesToFreeze)?
                    .seq;
                self.state = self.next_fault_state(latest_seq);
                Ok(self.state)
            }
        }
    }

    /// Clears buffered frames and re-arms the recorder while preserving sequence numbering.
    pub fn reset(&mut self) {
        self.slots.fill(None);
        self.head = 0;
        self.len = 0;
        self.dropped_frames = 0;
        self.last_timestamp_s = None;
        self.state = RecorderState::Armed;
    }

    fn fault_seq(&self) -> Option<u64> {
        match self.state {
            RecorderState::Armed => None,
            RecorderState::PostTrigger { fault_seq, .. } | RecorderState::Frozen { fault_seq } => {
                Some(fault_seq)
            }
        }
    }

    /// Exports all buffered frames chronologically with fault boundary metadata.
    pub fn export_window(&self) -> BlackboxWindow {
        let cap = self.config.capacity;
        let frames: Vec<RecordedFrame> = (0..self.len)
            .filter_map(|i| self.slots[(self.head + i) % cap])
            .collect();
        let fault_seq = self.fault_seq();
        let fault_index = fault_seq.and_then(|fs| frames.iter().position(|f| f.seq == fs));
        BlackboxWindow {
            frames,
            fault_seq,
            fault_index,
            dropped_frames: self.dropped_frames,
        }
    }
}

impl FlightRecorder {
    /// Exports a bounded slice around the fault frame, or the latest `pre_count` frames if armed.
    pub fn export_relative_window(&self, pre_count: usize, post_count: usize) -> BlackboxWindow {
        let cap = self.config.capacity;
        let fault_seq = self.fault_seq();
        let logical_fault = fault_seq.and_then(|fs| {
            (0..self.len).find(|i| self.slots[(self.head + i) % cap].is_some_and(|f| f.seq == fs))
        });
        let (start, end, fault_index) = if let Some(fidx) = logical_fault {
            let start = fidx.saturating_sub(pre_count);
            let end = fidx
                .saturating_add(1)
                .saturating_add(post_count)
                .min(self.len);
            (start, end, Some(fidx - start))
        } else {
            let keep = pre_count.min(self.len);
            (self.len - keep, self.len, None)
        };
        let frames = (start..end)
            .filter_map(|i| self.slots[(self.head + i) % cap])
            .collect();
        BlackboxWindow {
            frames,
            fault_seq,
            fault_index,
            dropped_frames: self.dropped_frames,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn construct_recorder() -> Result<(), Box<dyn std::error::Error>> {
        let _recorder = FlightRecorder::new(RecorderConfig::default())?;
        Ok(())
    }

    #[test]
    fn constructor_question_mark_and_invalid_config_display() {
        construct_recorder().unwrap();
        let err = RecorderConfig {
            capacity: 0,
            post_trigger_frames: 0,
            enforce_monotonic_ts: true,
        }
        .validate()
        .unwrap_err();
        assert_eq!(err, FlightRecorderError::InvalidCapacity);
        assert_eq!(
            err.to_string(),
            "recorder capacity must be greater than zero"
        );
    }

    fn sample(ts: f64, severity: FrameSeverity, fault_code: u16) -> FlightSample {
        FlightSample {
            timestamp_s: ts,
            agent_id: 7,
            severity,
            fault_code,
            position: [ts, 0.0, 10.0],
            velocity: [1.0, 0.0, 0.0],
        }
    }

    #[test]
    fn config_validation_rejects_invalid_bounds() {
        assert_eq!(
            FlightRecorder::new(RecorderConfig {
                capacity: 0,
                post_trigger_frames: 0,
                enforce_monotonic_ts: true
            })
            .unwrap_err(),
            FlightRecorderError::InvalidCapacity
        );
        assert_eq!(
            FlightRecorder::new(RecorderConfig {
                capacity: 4,
                post_trigger_frames: 4,
                enforce_monotonic_ts: true
            })
            .unwrap_err(),
            FlightRecorderError::InvalidPostTriggerWindow
        );
        assert!(FlightRecorder::new(RecorderConfig {
            capacity: 4,
            post_trigger_frames: 3,
            enforce_monotonic_ts: true
        })
        .is_ok());
    }

    #[test]
    fn ring_buffer_overwrites_oldest_and_counts_drops() {
        let mut rec = FlightRecorder::new(RecorderConfig {
            capacity: 3,
            post_trigger_frames: 1,
            enforce_monotonic_ts: true,
        })
        .unwrap();
        for i in 0..5 {
            assert_eq!(
                rec.record(sample(i as f64, FrameSeverity::Telemetry, 0)),
                Ok(RecorderState::Armed)
            );
        }
        assert_eq!(rec.len(), 3);
        assert_eq!(rec.dropped_frames(), 2);
        let seqs: Vec<u64> = rec.export_window().frames.iter().map(|f| f.seq).collect();
        assert_eq!(seqs, vec![2, 3, 4]);
    }

    #[test]
    fn rejects_invalid_and_backward_timestamps() {
        let mut rec = FlightRecorder::new(RecorderConfig {
            capacity: 4,
            post_trigger_frames: 1,
            enforce_monotonic_ts: true,
        })
        .unwrap();
        assert_eq!(
            rec.record(sample(-0.1, FrameSeverity::Telemetry, 0)),
            Err(FlightRecorderError::InvalidTimestamp)
        );
        assert_eq!(
            rec.record(sample(f64::NAN, FrameSeverity::Telemetry, 0)),
            Err(FlightRecorderError::InvalidTimestamp)
        );
        assert!(rec.record(sample(2.0, FrameSeverity::Telemetry, 0)).is_ok());
        assert_eq!(
            rec.record(sample(1.5, FrameSeverity::Telemetry, 0)),
            Err(FlightRecorderError::NonMonotonicTimestamp)
        );
    }

    #[test]
    fn freeze_on_fault_captures_post_window_then_locks() {
        let mut rec = FlightRecorder::new(RecorderConfig {
            capacity: 5,
            post_trigger_frames: 2,
            enforce_monotonic_ts: true,
        })
        .unwrap();
        for i in 0..4 {
            assert_eq!(
                rec.record(sample(i as f64, FrameSeverity::Telemetry, 0)),
                Ok(RecorderState::Armed)
            );
        }
        assert_eq!(
            rec.record(sample(4.0, FrameSeverity::Fault, 404)),
            Ok(RecorderState::PostTrigger {
                fault_seq: 4,
                remaining: 2
            })
        );
        assert_eq!(
            rec.record(sample(5.0, FrameSeverity::Warning, 1)),
            Ok(RecorderState::PostTrigger {
                fault_seq: 4,
                remaining: 1
            })
        );
        assert_eq!(
            rec.record(sample(6.0, FrameSeverity::Telemetry, 0)),
            Ok(RecorderState::Frozen { fault_seq: 4 })
        );
        assert_eq!(
            rec.record(sample(7.0, FrameSeverity::Telemetry, 0)),
            Err(FlightRecorderError::RecorderFrozen)
        );
        let win = rec.export_window();
        assert_eq!(win.fault_seq, Some(4));
        assert_eq!(
            win.pre_fault().iter().map(|f| f.seq).collect::<Vec<_>>(),
            vec![2, 3]
        );
        assert_eq!(win.fault_frame().unwrap().sample.fault_code, 404);
        assert_eq!(
            win.post_fault().iter().map(|f| f.seq).collect::<Vec<_>>(),
            vec![5, 6]
        );
    }

    #[test]
    fn zero_post_trigger_freezes_immediately_on_fault() {
        let mut rec = FlightRecorder::new(RecorderConfig {
            capacity: 1,
            post_trigger_frames: 0,
            enforce_monotonic_ts: true,
        })
        .unwrap();
        assert_eq!(
            rec.record(sample(1.0, FrameSeverity::Fault, 99)),
            Ok(RecorderState::Frozen { fault_seq: 0 })
        );
        assert!(rec.is_frozen());
        let win = rec.export_window();
        assert!(win.pre_fault().is_empty());
        assert!(win.post_fault().is_empty());
        assert_eq!(win.fault_frame().unwrap().seq, 0);
    }

    #[test]
    fn manual_trigger_fault_and_empty_guard() {
        let mut rec = FlightRecorder::new(RecorderConfig {
            capacity: 4,
            post_trigger_frames: 1,
            enforce_monotonic_ts: true,
        })
        .unwrap();
        assert_eq!(
            rec.trigger_fault(),
            Err(FlightRecorderError::NoFramesToFreeze)
        );
        assert!(rec.record(sample(1.0, FrameSeverity::Telemetry, 0)).is_ok());
        assert_eq!(
            rec.trigger_fault(),
            Ok(RecorderState::PostTrigger {
                fault_seq: 0,
                remaining: 1
            })
        );
        assert_eq!(
            rec.record(sample(2.0, FrameSeverity::Telemetry, 0)),
            Ok(RecorderState::Frozen { fault_seq: 0 })
        );
        assert_eq!(
            rec.trigger_fault(),
            Err(FlightRecorderError::RecorderFrozen)
        );
    }

    #[test]
    fn relative_window_slices_around_fault_and_armed_tail() {
        let mut rec = FlightRecorder::new(RecorderConfig {
            capacity: 6,
            post_trigger_frames: 2,
            enforce_monotonic_ts: false,
        })
        .unwrap();
        for i in 0..3 {
            rec.record(sample(i as f64, FrameSeverity::Telemetry, 0))
                .unwrap();
        }
        assert_eq!(
            rec.export_relative_window(2, 2)
                .frames
                .iter()
                .map(|f| f.seq)
                .collect::<Vec<_>>(),
            vec![1, 2]
        );
        rec.record(sample(1.0, FrameSeverity::Fault, 77)).unwrap();
        rec.record(sample(2.0, FrameSeverity::Telemetry, 0))
            .unwrap();
        rec.record(sample(3.0, FrameSeverity::Telemetry, 0))
            .unwrap();
        let rel = rec.export_relative_window(1, 1);
        assert_eq!(
            rel.frames.iter().map(|f| f.seq).collect::<Vec<_>>(),
            vec![2, 3, 4]
        );
        assert_eq!(rel.fault_index, Some(1));
        assert_eq!(rel.pre_fault().len(), 1);
        assert_eq!(rel.post_fault().len(), 1);
    }

    fn one_frame_requests(cap: usize) -> usize {
        let mut rec = FlightRecorder::new(RecorderConfig {
            capacity: cap,
            post_trigger_frames: 1,
            enforce_monotonic_ts: false,
        })
        .unwrap();
        for i in 0..(cap + 3) {
            rec.record(sample(i as f64, FrameSeverity::Telemetry, 0))
                .unwrap();
        }
        crate::test_alloc::reset();
        let win = rec.export_relative_window(1, 0);
        assert_eq!((win.len(), rec.dropped_frames() > 0), (1, true));
        crate::test_alloc::requests()
    }

    fn assert_matches_full(rec: &FlightRecorder, pre: usize, post: usize) {
        let full = rec.export_window();
        let rel = rec.export_relative_window(pre, post);
        let fidx = full.fault_index.expect("marker");
        let start = fidx.saturating_sub(pre);
        let end = fidx
            .saturating_add(1)
            .saturating_add(post)
            .min(full.frames.len());
        assert!(!rel.pre_fault().is_empty() && !rel.post_fault().is_empty());
        assert_eq!(rel.frames, full.frames[start..end]);
        assert_eq!(
            (rel.fault_index, rel.fault_seq, rel.dropped_frames),
            (Some(fidx - start), full.fault_seq, full.dropped_frames)
        );
    }

    #[test]
    fn relative_one_frame_read_does_not_copy_history() {
        let small = one_frame_requests(128);
        let large = one_frame_requests(4096);
        assert!(
            large <= small.saturating_add(2),
            "history copy {small} vs {large}"
        );
        let mut near_start = FlightRecorder::new(RecorderConfig {
            capacity: 8,
            post_trigger_frames: 6,
            enforce_monotonic_ts: false,
        })
        .unwrap();
        for i in 0..3 {
            near_start
                .record(sample(i as f64, FrameSeverity::Telemetry, 0))
                .unwrap();
        }
        near_start
            .record(sample(3.0, FrameSeverity::Fault, 1))
            .unwrap();
        for i in 0..6 {
            near_start
                .record(sample(4.0 + i as f64, FrameSeverity::Telemetry, 0))
                .unwrap();
        }
        assert_matches_full(&near_start, 1, 2);
        let mut near_end = FlightRecorder::new(RecorderConfig {
            capacity: 8,
            post_trigger_frames: 1,
            enforce_monotonic_ts: false,
        })
        .unwrap();
        for i in 0..10 {
            near_end
                .record(sample(i as f64, FrameSeverity::Telemetry, 0))
                .unwrap();
        }
        near_end
            .record(sample(10.0, FrameSeverity::Fault, 2))
            .unwrap();
        near_end
            .record(sample(11.0, FrameSeverity::Telemetry, 0))
            .unwrap();
        assert_matches_full(&near_end, 2, 1);
        let mut armed = FlightRecorder::new(RecorderConfig {
            capacity: 4,
            post_trigger_frames: 1,
            enforce_monotonic_ts: false,
        })
        .unwrap();
        armed
            .record(sample(1.0, FrameSeverity::Telemetry, 0))
            .unwrap();
        let empty = armed.export_relative_window(0, 3);
        assert!(empty.is_empty());
        assert_eq!(
            (empty.fault_seq, empty.fault_index, empty.dropped_frames),
            (None, None, 0)
        );
    }

    #[test]
    fn stale_fault_index_on_empty_partial_window() {
        let window = BlackboxWindow {
            frames: vec![],
            fault_seq: Some(99),
            fault_index: Some(3),
            dropped_frames: 0,
        };
        assert!(window.pre_fault().is_empty());
        assert!(window.fault_frame().is_none());
        assert!(window.post_fault().is_empty());
    }

    #[test]
    fn fault_marker_at_first_and_last_retained_frame() {
        let mk = |seq: u64| RecordedFrame {
            seq,
            sample: sample(seq as f64, FrameSeverity::Telemetry, 0),
        };
        let frames = vec![mk(1), mk(2), mk(3)];
        let first = BlackboxWindow {
            frames: frames.clone(),
            fault_seq: Some(1),
            fault_index: Some(0),
            dropped_frames: 0,
        };
        assert!(first.pre_fault().is_empty());
        assert_eq!(first.fault_frame().unwrap().seq, 1);
        assert_eq!(
            first.post_fault().iter().map(|f| f.seq).collect::<Vec<_>>(),
            vec![2, 3]
        );
        let last = BlackboxWindow {
            frames,
            fault_seq: Some(3),
            fault_index: Some(2),
            dropped_frames: 0,
        };
        assert_eq!(
            last.pre_fault().iter().map(|f| f.seq).collect::<Vec<_>>(),
            vec![1, 2]
        );
        assert_eq!(last.fault_frame().unwrap().seq, 3);
        assert!(last.post_fault().is_empty());
    }

    #[test]
    fn filtered_window_without_marker_is_deterministic() {
        let frames = vec![RecordedFrame {
            seq: 4,
            sample: sample(4.0, FrameSeverity::Telemetry, 0),
        }];
        let window = BlackboxWindow {
            frames,
            fault_seq: None,
            fault_index: None,
            dropped_frames: 0,
        };
        assert_eq!(window.pre_fault(), window.frames.as_slice());
        assert!(window.fault_frame().is_none());
        assert!(window.post_fault().is_empty());
    }

    #[test]
    fn reset_clears_buffer_and_preserves_monotonic_seq() {
        let mut rec = FlightRecorder::new(RecorderConfig {
            capacity: 3,
            post_trigger_frames: 0,
            enforce_monotonic_ts: true,
        })
        .unwrap();
        rec.record(sample(1.0, FrameSeverity::Fault, 10)).unwrap();
        assert!(rec.is_frozen());
        rec.reset();
        assert!(rec.is_empty());
        assert!(!rec.is_frozen());
        assert_eq!(rec.dropped_frames(), 0);
        assert_eq!(
            rec.record(sample(0.5, FrameSeverity::Telemetry, 0)),
            Ok(RecorderState::Armed)
        );
        assert_eq!(rec.latest().unwrap().seq, 1);
    }
}
