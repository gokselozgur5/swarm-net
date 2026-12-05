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

impl Default for WatchdogConfig {
    fn default() -> Self {
        Self { deadman_timeout_ms: 5_000, max_faulted_subsystems: 2 }
    }
}

impl WatchdogConfig {
    /// Validates fleet deadman timeout and faulted subsystem ceiling.
    pub fn validate(&self) -> Result<(), WatchdogError> {
        if self.deadman_timeout_ms == 0 || self.max_faulted_subsystems == 0 {
            return Err(WatchdogError::InvalidConfig);
        }
        Ok(())
    }
}

/// Snapshot of a single monitored subsystem at an evaluation timestamp.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SubsystemStatus {
    pub id: String,
    pub health: SubsystemHealth,
    pub action: RecoveryAction,
    pub missed_ticks: u32,
    pub last_heartbeat_ms: u64,
    pub critical: bool,
}

/// Escalation transition emitted when a subsystem enters a stricter recovery tier.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EscalationEvent {
    pub subsystem_id: String,
    pub health: SubsystemHealth,
    pub action: RecoveryAction,
    pub missed_ticks: u32,
    pub timestamp_ms: u64,
}

/// Fleet-wide health aggregate and deadman trigger summary.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FleetHealthSummary {
    pub total_subsystems: usize,
    pub healthy_count: usize,
    pub degraded_count: usize,
    pub failsafe_count: usize,
    pub deadman_tripped: bool,
    pub worst_action: RecoveryAction,
    pub faulted_subsystems: Vec<String>,
}

#[derive(Debug, Clone)]
struct SubsystemEntry {
    config: SubsystemConfig,
    last_heartbeat_ms: u64,
    health: SubsystemHealth,
    last_action: RecoveryAction,
    missed_ticks: u32,
}

/// Multi-subsystem heartbeat monitor with deadman timer and escalated recovery.
#[derive(Debug, Clone)]
pub struct SwarmWatchdog {
    config: WatchdogConfig,
    last_tick_ms: u64,
    subsystems: BTreeMap<String, SubsystemEntry>,
    total_escalations: u64,
}

impl SwarmWatchdog {
    /// Creates a validated multi-subsystem watchdog starting at `initial_ms`.
    pub fn new(config: WatchdogConfig, initial_ms: u64) -> Result<Self, WatchdogError> {
        config.validate()?;
        Ok(Self {
            config,
            last_tick_ms: initial_ms,
            subsystems: BTreeMap::new(),
            total_escalations: 0,
        })
    }

    fn advance_clock(&mut self, now_ms: u64) -> Result<(), WatchdogError> {
        if now_ms < self.last_tick_ms {
            return Err(WatchdogError::NonMonotonicTimestamp);
        }
        self.last_tick_ms = now_ms;
        Ok(())
    }

    /// Returns the number of currently registered subsystems.
    pub fn subsystem_count(&self) -> usize {
        self.subsystems.len()
    }
}
