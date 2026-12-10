/// Configuration for a drift-free fixed-period mission tick scheduler.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TickConfig {
    pub period_sec: f64,
    pub phase_offset_sec: f64,
}

/// Outcome returned when advancing the tick scheduler to a timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TickOutcome {
    pub tick_index: u64,
    pub fired: bool,
    pub missed_ticks: u64,
    pub next_deadline_sec: f64,
    pub phase_jitter_sec: f64,
}

/// Errors produced by invalid scheduler configuration or timestamps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TickError {
    InvalidPeriod,
    InvalidPhaseOffset,
    InvalidTimestamp,
    ClockMovedBackward,
}

/// Drift-free fixed-period phase-aligned tick scheduler.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MissionIntervalTick {
    config: TickConfig,
    last_time_sec: Option<f64>,
    last_tick_index: Option<u64>,
}

impl MissionIntervalTick {
    /// Create a new scheduler after validating period and phase offset.
    pub fn new(config: TickConfig) -> Result<Self, TickError> {
        if !config.period_sec.is_finite() || config.period_sec <= 0.0 {
            return Err(TickError::InvalidPeriod);
        }
        if !config.phase_offset_sec.is_finite() {
            return Err(TickError::InvalidPhaseOffset);
        }
        Ok(Self {
            config,
            last_time_sec: None,
            last_tick_index: None,
        })
    }

    /// Advance the scheduler to `now_sec` and report tick firing, missed ticks, and phase jitter.
    pub fn step(&mut self, now_sec: f64) -> Result<TickOutcome, TickError> {
        if !now_sec.is_finite() {
            return Err(TickError::InvalidTimestamp);
        }
        if let Some(prev) = self.last_time_sec {
            if now_sec < prev {
                return Err(TickError::ClockMovedBackward);
            }
        }
        self.last_time_sec = Some(now_sec);
        let elapsed = now_sec - self.config.phase_offset_sec;
        if elapsed < 0.0 {
            return Ok(TickOutcome {
                tick_index: 0,
                fired: false,
                missed_ticks: 0,
                next_deadline_sec: self.config.phase_offset_sec,
                phase_jitter_sec: 0.0,
            });
        }
        let idx = (elapsed / self.config.period_sec).floor() as u64;
        let scheduled = self.config.phase_offset_sec + (idx as f64) * self.config.period_sec;
        let next_deadline_sec =
            self.config.phase_offset_sec + ((idx + 1) as f64) * self.config.period_sec;
        let (fired, missed_ticks) = match self.last_tick_index {
            None => (true, idx),
            Some(prev_idx) if idx > prev_idx => (true, idx - prev_idx - 1),
            Some(_) => (false, 0),
        };
        if fired {
            self.last_tick_index = Some(idx);
        }
        Ok(TickOutcome {
            tick_index: idx,
            fired,
            missed_ticks,
            next_deadline_sec,
            phase_jitter_sec: now_sec - scheduled,
        })
    }
}
