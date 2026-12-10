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

/// Result of polling [`CmdAckTracker`] at a given timestamp.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PollOutcome {
    /// Command IDs due for retransmission at this tick.
    pub due_retries: Vec<u64>,
    /// Command IDs that exceeded `max_retries` and were removed.
    pub failed: Vec<u64>,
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

    /// Registers a newly sent command ID at `now_s`.
    pub fn register(&mut self, cmd_id: u64, now_s: f64) -> bool {
        if !now_s.is_finite() {
            return false;
        }
        self.pending.insert(
            cmd_id,
            PendingCmd {
                last_sent_s: now_s,
                retries_used: 0,
            },
        );
        true
    }

    /// Marks `cmd_id` as acknowledged and removes it from tracking.
    pub fn ack(&mut self, cmd_id: u64) -> bool {
        self.pending.remove(&cmd_id).is_some()
    }

    /// Advances the tracker to `now_s`, returning due retries and failed IDs.
    pub fn poll(&mut self, now_s: f64) -> PollOutcome {
        let mut outcome = PollOutcome::default();
        if !now_s.is_finite() {
            return outcome;
        }
        let ids: Vec<u64> = self.pending.keys().copied().collect();
        for cmd_id in ids {
            let Some(entry) = self.pending.get_mut(&cmd_id) else {
                continue;
            };
            if now_s - entry.last_sent_s < self.config.retry_timeout_s {
                continue;
            }
            if entry.retries_used < self.config.max_retries {
                entry.retries_used += 1;
                entry.last_sent_s = now_s;
                outcome.due_retries.push(cmd_id);
            } else {
                self.pending.remove(&cmd_id);
                outcome.failed.push(cmd_id);
            }
        }
        outcome
    }
}
