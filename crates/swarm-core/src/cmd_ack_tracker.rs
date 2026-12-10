//! Reliable UAV command-acknowledgement timeout and retry tracker.

use std::collections::BTreeMap;

/// Error returned for invalid tracker configuration or time inputs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CmdAckError {
    /// Retry timeout must be finite and strictly positive.
    InvalidTimeout,
    /// Maximum retry count must be at least 1.
    ZeroMaxRetries,
}

/// Configuration for [`CmdAckTracker`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CmdAckConfig {
    /// Seconds before an unacknowledged command is retried.
    pub retry_timeout_s: f64,
    /// Maximum number of retransmission attempts before failing.
    pub max_retries: u32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct PendingCmd {
    last_sent_s: f64,
    retries_used: u32,
}

/// Tracks pending UAV command IDs, retry schedules, and max-retry failures.
#[derive(Debug, Clone)]
pub struct CmdAckTracker {
    config: CmdAckConfig,
    pending: BTreeMap<u64, PendingCmd>,
}

impl CmdAckTracker {
    /// Creates a new tracker after validating timeout and retry bounds.
    pub fn new(config: CmdAckConfig) -> Result<Self, CmdAckError> {
        if !config.retry_timeout_s.is_finite() || config.retry_timeout_s <= 0.0 {
            return Err(CmdAckError::InvalidTimeout);
        }
        if config.max_retries == 0 {
            return Err(CmdAckError::ZeroMaxRetries);
        }
        Ok(Self {
            config,
            pending: BTreeMap::new(),
        })
    }

    /// Returns the number of commands currently awaiting acknowledgement.
    pub fn pending_count(&self) -> usize {
        self.pending.len()
    }
}
