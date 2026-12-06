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

    /// Appends a frame, enforcing finite, non-decreasing timestamps.
    pub fn record(&mut self, frame: ReplayFrame) -> Result<(), &'static str> {
        if !frame.timestamp_secs.is_finite() {
            return Err("replay frame timestamp must be finite");
        }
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

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_frame(tick: u64, ts: f64, drone_id: u32) -> ReplayFrame {
        ReplayFrame {
            tick,
            timestamp_secs: ts,
            drone_id,
            payload: vec![drone_id as u8],
        }
    }

    #[test]
    fn record_rejects_non_finite_timestamp_without_stalling_playback() {
        let mut log = ReplayLog::new();
        assert!(log.record(sample_frame(1, f64::NAN, 1)).is_err());
        assert_eq!(log.len(), 0);

        assert!(log.record(sample_frame(1, 1.0, 1)).is_ok());
        assert!(log.record(sample_frame(2, 1.0, 2)).is_ok());
        let count = log.len();
        assert!(log.record(sample_frame(3, f64::INFINITY, 3)).is_err());
        assert_eq!(log.len(), count);
        assert_eq!(log.frames()[0].drone_id, 1);
        assert_eq!(log.frames()[1].drone_id, 2);

        assert!(log.record(sample_frame(4, 2.0, 4)).is_ok());
        let mut player = ReplayPlayer::new(&log);
        let played = player.step_until(3.0);
        assert_eq!(played.len(), 3);
        assert_eq!(played[2].timestamp_secs, 2.0);
        assert!(player.is_finished());
    }

    #[test]
    fn record_rejects_backward_timestamps() {
        let mut log = ReplayLog::new();
        assert!(log.is_empty());
        assert!(log.record(sample_frame(1, 1.0, 1)).is_ok());
        assert!(log.record(sample_frame(2, 0.5, 1)).is_err());
        assert_eq!(log.len(), 1);
    }

    #[test]
    fn player_steps_and_seeks_deterministically() {
        let mut log = ReplayLog::new();
        log.record(sample_frame(1, 0.5, 1)).unwrap();
        log.record(sample_frame(2, 1.0, 2)).unwrap();
        log.record(sample_frame(3, 2.0, 3)).unwrap();

        let mut player = ReplayPlayer::new(&log);
        assert_eq!(player.step_until(1.0).len(), 2);
        assert!(!player.is_finished());
        assert_eq!(player.step_until(2.5).len(), 1);
        assert!(player.is_finished());

        player.seek(1.0);
        assert_eq!(player.step_until(1.5).len(), 1);
        player.reset();
        assert_eq!(player.step_until(0.5).len(), 1);
    }
}
