//! Multi-channel software task watchdog bank for UAV flight-stack health.

/// Errors returned by [`TaskWatchdogBank`] operations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WatchdogError {
    DuplicateChannel(u8),
    UnknownChannel(u8),
    InvalidTimeout(f64),
    InvalidTimestamp(f64),
    ChannelLimitExceeded,
}

/// Single monitored subsystem watchdog channel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WatchdogChannel {
    pub id: u8,
    pub timeout_s: f64,
    pub last_pet_s: f64,
    pub tripped: bool,
}

/// Multi-channel software task watchdog bank (up to 64 channels).
#[derive(Debug, Clone, Default)]
pub struct TaskWatchdogBank {
    channels: Vec<WatchdogChannel>,
}

impl TaskWatchdogBank {
    /// Creates an empty watchdog bank.
    pub fn new() -> Self {
        Self {
            channels: Vec::new(),
        }
    }

    pub(crate) fn validate_timeout(timeout_s: f64) -> Result<f64, WatchdogError> {
        if !timeout_s.is_finite() || timeout_s <= 0.0 {
            return Err(WatchdogError::InvalidTimeout(timeout_s));
        }
        Ok(timeout_s)
    }

    pub(crate) fn validate_timestamp(now_s: f64) -> Result<f64, WatchdogError> {
        if !now_s.is_finite() {
            return Err(WatchdogError::InvalidTimestamp(now_s));
        }
        Ok(now_s)
    }
}
