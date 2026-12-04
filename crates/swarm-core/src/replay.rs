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

/// Deterministic cursor-based player over a `ReplayLog`.
#[derive(Debug, Clone)]
pub struct ReplayPlayer<'a> {
    log: &'a ReplayLog,
    cursor: usize,
}

impl<'a> ReplayPlayer<'a> {
    pub fn new(log: &'a ReplayLog) -> Self {
        Self { log, cursor: 0 }
    }

    /// Emits all frames with `timestamp_secs <= target_secs` from the current cursor.
    pub fn step_until(&mut self, target_secs: f64) -> &[ReplayFrame] {
        let start = self.cursor;
        let frames = self.log.frames();
        while self.cursor < frames.len() && frames[self.cursor].timestamp_secs <= target_secs {
            self.cursor += 1;
        }
        &frames[start..self.cursor]
    }

    /// Resets the cursor to the first frame at or after `target_secs`.
    pub fn seek(&mut self, target_secs: f64) {
        let frames = self.log.frames();
        self.cursor = frames.partition_point(|f| f.timestamp_secs < target_secs);
    }

    pub fn reset(&mut self) {
        self.cursor = 0;
    }

    pub fn is_finished(&self) -> bool {
        self.cursor >= self.log.len()
    }
}
