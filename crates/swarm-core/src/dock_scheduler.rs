//! Multi-UAV charging dock queue ordering, pad reservation, and turnaround scheduling.

use std::cmp::Ordering;

/// Errors returned by multi-UAV dock scheduling operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DockSchedulerError {
    InvalidConfig,
    InvalidRequest,
    InvalidTime,
    PadNotFound,
    PadIdle,
    DuplicateDrone,
}

/// Dispatch urgency tier for a UAV requesting dock access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum DockPriority {
    Normal = 0,
    High = 1,
    Emergency = 2,
}

/// Configuration for multi-pad charging dock capacity and turnaround rates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockSchedulerConfig {
    pub pad_count: usize,
    pub charge_rate_pct_per_sec: f64,
    pub target_soc_pct: f64,
    pub landing_overhead_sec: f64,
    pub takeoff_overhead_sec: f64,
}

impl Default for DockSchedulerConfig {
    fn default() -> Self {
        Self {
            pad_count: 2,
            charge_rate_pct_per_sec: 1.5,
            target_soc_pct: 95.0,
            landing_overhead_sec: 12.0,
            takeoff_overhead_sec: 8.0,
        }
    }
}

impl DockSchedulerConfig {
    /// Validates pad count, charging rate, target SoC, and overhead durations.
    pub fn validate(&self) -> Result<(), DockSchedulerError> {
        let non_neg = [self.landing_overhead_sec, self.takeoff_overhead_sec]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0);
        if self.pad_count == 0
            || !self.charge_rate_pct_per_sec.is_finite()
            || self.charge_rate_pct_per_sec <= 0.0
            || !(0.0..=100.0).contains(&self.target_soc_pct)
            || !non_neg
        {
            return Err(DockSchedulerError::InvalidConfig);
        }
        Ok(())
    }
}

/// Incoming UAV request for charging dock access.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockRequest {
    pub drone_id: u32,
    pub soc_pct: f64,
    pub battery_margin_pct: f64,
    pub priority: DockPriority,
    pub arrival_sec: f64,
}

impl DockRequest {
    /// Validates finite battery metrics and non-negative arrival timestamp.
    pub fn validate(&self) -> Result<(), DockSchedulerError> {
        if !(0.0..=100.0).contains(&self.soc_pct)
            || !self.battery_margin_pct.is_finite()
            || !self.arrival_sec.is_finite()
            || self.arrival_sec < 0.0
        {
            return Err(DockSchedulerError::InvalidRequest);
        }
        Ok(())
    }
}
