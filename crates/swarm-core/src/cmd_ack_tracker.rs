//! Reliable UAV command-acknowledgement timeout and retry tracker.

use std::collections::BTreeMap;

/// Error returned for invalid tracker configuration or time inputs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CmdAckError {
    /// Retry timeout must be finite and strictly positive.
    InvalidTimeout,
    /// Maximum retry count must be at least 1.
    ZeroMaxRetries,
    /// Poll clock must be finite.
    NonFiniteClock,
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
    pub fn poll(&mut self, now_s: f64) -> Result<PollOutcome, CmdAckError> {
        if !now_s.is_finite() {
            return Err(CmdAckError::NonFiniteClock);
        }
        let mut outcome = PollOutcome::default();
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
        Ok(outcome)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config() {
        for bad_t in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let cfg = CmdAckConfig {
                retry_timeout_s: bad_t,
                max_retries: 2,
            };
            assert_eq!(
                CmdAckTracker::new(cfg).unwrap_err(),
                CmdAckError::InvalidTimeout
            );
        }
        let zero = CmdAckConfig {
            retry_timeout_s: 1.0,
            max_retries: 0,
        };
        assert_eq!(
            CmdAckTracker::new(zero).unwrap_err(),
            CmdAckError::ZeroMaxRetries
        );
    }

    #[test]
    fn ack_removes_pending_command() {
        let cfg = CmdAckConfig {
            retry_timeout_s: 1.0,
            max_retries: 2,
        };
        let mut tracker = CmdAckTracker::new(cfg).unwrap();
        assert!(tracker.register(42, 0.0));
        assert_eq!(tracker.pending_count(), 1);
        assert!(tracker.ack(42));
        assert!(!tracker.ack(42));
        assert_eq!(tracker.pending_count(), 0);
    }

    #[test]
    fn poll_schedules_retries_and_expires_after_max() {
        let cfg = CmdAckConfig {
            retry_timeout_s: 1.0,
            max_retries: 2,
        };
        let mut tracker = CmdAckTracker::new(cfg).unwrap();
        tracker.register(7, 0.0);
        assert_eq!(tracker.poll(0.5).unwrap(), PollOutcome::default());
        assert_eq!(tracker.poll(1.0).unwrap().due_retries, vec![7]);
        assert_eq!(tracker.poll(2.0).unwrap().due_retries, vec![7]);
        let expired = tracker.poll(3.0).unwrap();
        assert!(expired.due_retries.is_empty());
        assert_eq!(expired.failed, vec![7]);
        assert_eq!(tracker.pending_count(), 0);
    }

    #[test]
    fn poll_rejects_non_finite_clock() {
        let cfg = CmdAckConfig {
            retry_timeout_s: 1.0,
            max_retries: 2,
        };
        let mut tracker = CmdAckTracker::new(cfg).unwrap();
        assert!(tracker.register(7, 0.0));
        assert_eq!(tracker.poll(f64::NAN), Err(CmdAckError::NonFiniteClock));
        assert_eq!(tracker.pending_count(), 1);
    }
}
