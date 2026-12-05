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
