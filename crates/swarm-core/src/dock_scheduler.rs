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
