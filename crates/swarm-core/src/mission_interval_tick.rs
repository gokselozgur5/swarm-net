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
}
