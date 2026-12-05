//! Multi-subsystem heartbeat and deadman watchdog with escalated recovery.

use std::collections::BTreeMap;

/// Errors returned by watchdog configuration, registration, and tick operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatchdogError {
    InvalidConfig,
    InvalidInput,
    DuplicateSubsystem,
    UnknownSubsystem,
    NonMonotonicTimestamp,
}

/// Health classification for a monitored subsystem.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SubsystemHealth {
    Healthy,
    Warning,
    Degraded,
    Quarantined,
    Failsafe,
}

/// Escalated recovery action issued when heartbeat deadlines are missed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum RecoveryAction {
    None,
    Warn,
    SoftRestart,
    Quarantine,
    EmergencyFailsafe,
}

/// Per-subsystem timeout and miss-count escalation thresholds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SubsystemConfig {
    pub timeout_ms: u64,
    pub warn_misses: u32,
    pub restart_misses: u32,
    pub quarantine_misses: u32,
    pub failsafe_misses: u32,
    pub critical: bool,
}

impl Default for SubsystemConfig {
    fn default() -> Self {
        Self {
            timeout_ms: 1_000,
            warn_misses: 1,
            restart_misses: 2,
            quarantine_misses: 3,
            failsafe_misses: 5,
            critical: false,
        }
    }
}

impl SubsystemConfig {
    /// Validates non-zero timeout and strictly increasing escalation thresholds.
    pub fn validate(&self) -> Result<(), WatchdogError> {
        let ordered = self.warn_misses > 0
            && self.warn_misses < self.restart_misses
            && self.restart_misses < self.quarantine_misses
            && self.quarantine_misses < self.failsafe_misses;
        if self.timeout_ms == 0 || !ordered {
            return Err(WatchdogError::InvalidConfig);
        }
        Ok(())
    }
}

/// Fleet-level deadman watchdog configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WatchdogConfig {
    pub deadman_timeout_ms: u64,
    pub max_faulted_subsystems: usize,
}
