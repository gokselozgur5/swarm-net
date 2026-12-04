//! Deterministic telemetry recording and playback primitives.

/// A single timestamped telemetry frame in a replay log.
#[derive(Debug, Clone, PartialEq)]
pub struct ReplayFrame {
    pub tick: u64,
    pub timestamp_secs: f64,
    pub drone_id: u32,
    pub payload: Vec<u8>,
}

/// Append-only log of ordered telemetry frames.
#[derive(Debug, Default, Clone)]
pub struct ReplayLog {
    frames: Vec<ReplayFrame>,
}

impl ReplayLog {
    pub fn new() -> Self {
        Self::default()
    }

    /// Appends a frame, enforcing non-decreasing timestamps.
    pub fn record(&mut self, frame: ReplayFrame) -> Result<(), &'static str> {
        if let Some(last) = self.frames.last() {
            if frame.timestamp_secs < last.timestamp_secs {
                return Err("replay frame timestamp cannot move backward");
            }
        }
        self.frames.push(frame);
        Ok(())
    }

    pub fn len(&self) -> usize {
        self.frames.len()
    }

    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }

    pub fn frames(&self) -> &[ReplayFrame] {
        &self.frames
    }
}
