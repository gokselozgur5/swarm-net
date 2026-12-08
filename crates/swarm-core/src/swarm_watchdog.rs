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
        Self {
            deadman_timeout_ms: 5_000,
            max_faulted_subsystems: 2,
        }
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

    /// Returns the latest monotonic clock timestamp seen by the watchdog.
    pub fn last_tick_ms(&self) -> u64 {
        self.last_tick_ms
    }

    /// Returns cumulative escalation transitions emitted across all subsystems.
    pub fn total_escalations(&self) -> u64 {
        self.total_escalations
    }

    /// Registers a subsystem with its per-subsystem timeout and escalation thresholds.
    pub fn register_subsystem(
        &mut self,
        id: impl Into<String>,
        config: SubsystemConfig,
        now_ms: u64,
    ) -> Result<(), WatchdogError> {
        let key = id.into();
        if key.trim().is_empty() {
            return Err(WatchdogError::InvalidInput);
        }
        config.validate()?;
        if self.subsystems.contains_key(&key) {
            return Err(WatchdogError::DuplicateSubsystem);
        }
        if config.critical && config.timeout_ms > self.config.deadman_timeout_ms {
            return Err(WatchdogError::InvalidConfig);
        }
        self.advance_clock(now_ms)?;
        self.subsystems.insert(
            key,
            SubsystemEntry {
                config,
                last_heartbeat_ms: now_ms,
                health: SubsystemHealth::Healthy,
                last_action: RecoveryAction::None,
                missed_ticks: 0,
            },
        );
        Ok(())
    }

    /// Removes a subsystem from active watchdog monitoring.
    pub fn unregister_subsystem(&mut self, id: &str) -> Result<(), WatchdogError> {
        self.subsystems
            .remove(id)
            .map(|_| ())
            .ok_or(WatchdogError::UnknownSubsystem)
    }

    /// Records a monotonic heartbeat for `id`, restoring its health to `Healthy`.
    pub fn record_heartbeat(&mut self, id: &str, now_ms: u64) -> Result<(), WatchdogError> {
        if now_ms < self.last_tick_ms {
            return Err(WatchdogError::NonMonotonicTimestamp);
        }
        let entry = self
            .subsystems
            .get_mut(id)
            .ok_or(WatchdogError::UnknownSubsystem)?;
        self.last_tick_ms = now_ms;
        entry.last_heartbeat_ms = now_ms;
        entry.missed_ticks = 0;
        entry.health = SubsystemHealth::Healthy;
        entry.last_action = RecoveryAction::None;
        Ok(())
    }

    /// Resets escalation state and heartbeat baseline for a subsystem at `now_ms`.
    pub fn reset_subsystem(&mut self, id: &str, now_ms: u64) -> Result<(), WatchdogError> {
        self.record_heartbeat(id, now_ms)
    }

    /// Evaluates all subsystem deadlines at `now_ms` and emits new escalation transitions.
    pub fn tick(&mut self, now_ms: u64) -> Result<Vec<EscalationEvent>, WatchdogError> {
        self.advance_clock(now_ms)?;
        let deadman_ms = self.config.deadman_timeout_ms;
        let mut events = Vec::new();
        for (id, entry) in &mut self.subsystems {
            let (misses, health, action) = evaluate_entry(entry, now_ms, deadman_ms);
            entry.missed_ticks = misses;
            if action > entry.last_action {
                self.total_escalations += 1;
                events.push(EscalationEvent {
                    subsystem_id: id.clone(),
                    health,
                    action,
                    missed_ticks: misses,
                    timestamp_ms: now_ms,
                });
            }
            entry.health = health;
            entry.last_action = action;
        }
        Ok(events)
    }

    /// Returns a live status snapshot for `id` evaluated at `now_ms`.
    pub fn subsystem_status(
        &self,
        id: &str,
        now_ms: u64,
    ) -> Result<SubsystemStatus, WatchdogError> {
        if now_ms < self.last_tick_ms {
            return Err(WatchdogError::NonMonotonicTimestamp);
        }
        let entry = self
            .subsystems
            .get(id)
            .ok_or(WatchdogError::UnknownSubsystem)?;
        let (missed_ticks, health, action) =
            evaluate_entry(entry, now_ms, self.config.deadman_timeout_ms);
        Ok(SubsystemStatus {
            id: id.to_string(),
            health,
            action,
            missed_ticks,
            last_heartbeat_ms: entry.last_heartbeat_ms,
            critical: entry.config.critical,
        })
    }

    /// Computes a deterministic fleet health summary and deadman status at `now_ms`.
    pub fn fleet_health_summary(&self, now_ms: u64) -> Result<FleetHealthSummary, WatchdogError> {
        if now_ms < self.last_tick_ms {
            return Err(WatchdogError::NonMonotonicTimestamp);
        }
        let (mut healthy, mut degraded, mut failsafe) = (0usize, 0usize, 0usize);
        let (mut worst, mut critical_failsafe, mut faulted) =
            (RecoveryAction::None, false, Vec::new());
        for (id, entry) in &self.subsystems {
            let (_, health, action) = evaluate_entry(entry, now_ms, self.config.deadman_timeout_ms);
            worst = worst.max(action);
            match health {
                SubsystemHealth::Healthy => healthy += 1,
                SubsystemHealth::Failsafe => {
                    failsafe += 1;
                    faulted.push(id.clone());
                    critical_failsafe |= entry.config.critical;
                }
                _ => {
                    degraded += 1;
                    faulted.push(id.clone());
                }
            }
        }
        let deadman_tripped =
            critical_failsafe || (degraded + failsafe) >= self.config.max_faulted_subsystems;
        Ok(FleetHealthSummary {
            total_subsystems: self.subsystems.len(),
            healthy_count: healthy,
            degraded_count: degraded,
            failsafe_count: failsafe,
            deadman_tripped,
            worst_action: worst,
            faulted_subsystems: faulted,
        })
    }
}

fn evaluate_entry(
    entry: &SubsystemEntry,
    now_ms: u64,
    deadman_ms: u64,
) -> (u32, SubsystemHealth, RecoveryAction) {
    let elapsed = now_ms.saturating_sub(entry.last_heartbeat_ms);
    let misses = u32::try_from(elapsed / entry.config.timeout_ms).unwrap_or(u32::MAX);
    let (mut health, mut action) = classify_misses(misses, &entry.config);
    if entry.config.critical && elapsed >= deadman_ms {
        health = SubsystemHealth::Failsafe;
        action = RecoveryAction::EmergencyFailsafe;
    }
    (misses, health, action)
}

fn classify_misses(misses: u32, cfg: &SubsystemConfig) -> (SubsystemHealth, RecoveryAction) {
    if misses >= cfg.failsafe_misses {
        (SubsystemHealth::Failsafe, RecoveryAction::EmergencyFailsafe)
    } else if misses >= cfg.quarantine_misses {
        (SubsystemHealth::Quarantined, RecoveryAction::Quarantine)
    } else if misses >= cfg.restart_misses {
        (SubsystemHealth::Degraded, RecoveryAction::SoftRestart)
    } else if misses >= cfg.warn_misses {
        (SubsystemHealth::Warning, RecoveryAction::Warn)
    } else {
        (SubsystemHealth::Healthy, RecoveryAction::None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_configs() {
        let zero_to = SubsystemConfig {
            timeout_ms: 0,
            ..Default::default()
        };
        assert_eq!(zero_to.validate(), Err(WatchdogError::InvalidConfig));

        let bad_order = SubsystemConfig {
            warn_misses: 2,
            restart_misses: 2,
            ..Default::default()
        };
        assert_eq!(bad_order.validate(), Err(WatchdogError::InvalidConfig));

        let bad_wd = WatchdogConfig {
            deadman_timeout_ms: 0,
            max_faulted_subsystems: 1,
        };
        assert_eq!(
            SwarmWatchdog::new(bad_wd, 0).unwrap_err(),
            WatchdogError::InvalidConfig
        );
    }

    #[test]
    fn critical_timeout_cannot_exceed_the_deadman_timeout() {
        let policy = WatchdogConfig::default();
        let limit = policy.deadman_timeout_ms;
        let mut monitor = SwarmWatchdog::new(policy, 0).unwrap();
        let mut subsystem = SubsystemConfig {
            critical: true,
            timeout_ms: limit + 1,
            ..Default::default()
        };
        assert_eq!(
            monitor.register_subsystem("battery", subsystem, 10),
            Err(WatchdogError::InvalidConfig)
        );
        subsystem.timeout_ms = limit;
        monitor.register_subsystem("battery", subsystem, 0).unwrap();
        subsystem.critical = false;
        subsystem.timeout_ms = limit + 1;
        monitor.register_subsystem("display", subsystem, 0).unwrap();
    }

    #[test]
    fn register_unregister_and_duplicate_checks() {
        let mut wd = SwarmWatchdog::new(WatchdogConfig::default(), 100).unwrap();
        let cfg = SubsystemConfig::default();
        assert_eq!(
            wd.register_subsystem(" ", cfg, 100),
            Err(WatchdogError::InvalidInput)
        );
        wd.register_subsystem("nav", cfg, 100).unwrap();
        assert_eq!(
            wd.register_subsystem("nav", cfg, 110),
            Err(WatchdogError::DuplicateSubsystem)
        );
        assert_eq!(wd.subsystem_count(), 1);
        wd.unregister_subsystem("nav").unwrap();
        assert_eq!(
            wd.unregister_subsystem("nav"),
            Err(WatchdogError::UnknownSubsystem)
        );
    }

    #[test]
    fn escalates_across_tiers_without_duplicates_and_recovers() {
        let mut wd = SwarmWatchdog::new(WatchdogConfig::default(), 0).unwrap();
        let cfg = SubsystemConfig {
            timeout_ms: 100,
            ..Default::default()
        };
        wd.register_subsystem("comms", cfg, 0).unwrap();

        assert!(wd.tick(99).unwrap().is_empty());
        assert_eq!(wd.tick(100).unwrap()[0].action, RecoveryAction::Warn);
        assert!(wd.tick(150).unwrap().is_empty());
        assert_eq!(wd.tick(200).unwrap()[0].action, RecoveryAction::SoftRestart);
        assert_eq!(wd.tick(300).unwrap()[0].action, RecoveryAction::Quarantine);
        assert_eq!(
            wd.tick(500).unwrap()[0].action,
            RecoveryAction::EmergencyFailsafe
        );
        assert_eq!(wd.total_escalations(), 4);

        wd.record_heartbeat("comms", 520).unwrap();
        let status = wd.subsystem_status("comms", 520).unwrap();
        assert_eq!(status.health, SubsystemHealth::Healthy);
        assert_eq!(status.action, RecoveryAction::None);
        assert_eq!(wd.tick(620).unwrap()[0].action, RecoveryAction::Warn);
    }

    #[test]
    fn reset_subsystem_clears_fault_and_unknown_errors() {
        let mut wd = SwarmWatchdog::new(WatchdogConfig::default(), 0).unwrap();
        wd.register_subsystem("imu", SubsystemConfig::default(), 0)
            .unwrap();
        assert_eq!(
            wd.tick(2_000).unwrap()[0].action,
            RecoveryAction::SoftRestart
        );
        wd.reset_subsystem("imu", 2_100).unwrap();
        assert_eq!(wd.subsystem_status("imu", 2_100).unwrap().missed_ticks, 0);
        assert_eq!(
            wd.record_heartbeat("missing", 2_100),
            Err(WatchdogError::UnknownSubsystem)
        );
    }

    #[test]
    fn deadman_and_fleet_summary_aggregate_faults() {
        let wd_cfg = WatchdogConfig {
            deadman_timeout_ms: 400,
            max_faulted_subsystems: 2,
        };
        let mut wd = SwarmWatchdog::new(wd_cfg, 0).unwrap();
        let crit = SubsystemConfig {
            timeout_ms: 200,
            critical: true,
            ..Default::default()
        };
        let aux = SubsystemConfig {
            timeout_ms: 150,
            critical: false,
            ..Default::default()
        };
        wd.register_subsystem("flight_ctrl", crit, 0).unwrap();
        wd.register_subsystem("lidar", aux, 0).unwrap();

        wd.record_heartbeat("flight_ctrl", 180).unwrap();
        let warn_summary = wd.fleet_health_summary(180).unwrap();
        assert_eq!(warn_summary.healthy_count, 1);
        assert_eq!(warn_summary.degraded_count, 1);
        assert!(!warn_summary.deadman_tripped);

        let tripped = wd.fleet_health_summary(600).unwrap();
        assert!(tripped.deadman_tripped);
        assert_eq!(tripped.failsafe_count, 1);
        assert_eq!(tripped.worst_action, RecoveryAction::EmergencyFailsafe);
        assert_eq!(tripped.faulted_subsystems, vec!["flight_ctrl", "lidar"]);
    }

    #[test]
    fn duplicate_registration_does_not_advance_clock() {
        let mut wd = SwarmWatchdog::new(WatchdogConfig::default(), 0).unwrap();
        let cfg = SubsystemConfig::default();
        let display_cfg = SubsystemConfig {
            timeout_ms: 500,
            ..Default::default()
        };

        wd.register_subsystem("nav", cfg, 1).unwrap();
        assert_eq!(wd.last_tick_ms(), 1);
        assert_eq!(wd.subsystem_count(), 1);
        let nav_before = wd.subsystem_status("nav", 1).unwrap();

        assert_eq!(
            wd.register_subsystem("nav", cfg, 10),
            Err(WatchdogError::DuplicateSubsystem)
        );
        assert_eq!(wd.last_tick_ms(), 1);
        assert_eq!(wd.subsystem_count(), 1);
        assert_eq!(wd.subsystem_status("nav", 1).unwrap(), nav_before);

        wd.register_subsystem("display", display_cfg, 2).unwrap();
        assert_eq!(wd.last_tick_ms(), 2);
        assert_eq!(wd.subsystem_count(), 2);

        wd.record_heartbeat("nav", 2).unwrap();
        assert_eq!(wd.last_tick_ms(), 2);
        assert_eq!(
            wd.subsystem_status("display", 2).unwrap().last_heartbeat_ms,
            2
        );
    }

    #[test]
    fn rejects_non_monotonic_timestamps() {
        let mut wd = SwarmWatchdog::new(WatchdogConfig::default(), 500).unwrap();
        let cfg = SubsystemConfig::default();
        assert_eq!(
            wd.register_subsystem("gps", cfg, 400),
            Err(WatchdogError::NonMonotonicTimestamp)
        );
        wd.register_subsystem("gps", cfg, 500).unwrap();
        assert_eq!(
            wd.record_heartbeat("gps", 499),
            Err(WatchdogError::NonMonotonicTimestamp)
        );
        assert_eq!(wd.tick(450), Err(WatchdogError::NonMonotonicTimestamp));
        assert_eq!(
            wd.fleet_health_summary(499).unwrap_err(),
            WatchdogError::NonMonotonicTimestamp
        );
        assert_eq!(wd.last_tick_ms(), 500);
    }
}
