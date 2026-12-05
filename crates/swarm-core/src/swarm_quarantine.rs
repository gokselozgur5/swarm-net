//! Byzantine and spoofed node quarantine with trust decay and hysteresis rehabilitation.

use std::collections::BTreeMap;

use crate::vec3::Vec3;

/// Errors returned by swarm quarantine evaluation and state tracking.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuarantineError {
    InvalidConfig,
    InvalidInput,
    UnknownNode,
}

/// Trust classification of a tracked swarm node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeTrustState {
    Trusted,
    Suspect,
    Quarantined,
}

/// Thresholds and decay parameters governing anomaly scoring and quarantine latch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuarantineConfig {
    pub max_speed_mps: f64,
    pub jump_margin_m: f64,
    pub signature_penalty: f64,
    pub jump_penalty_scale: f64,
    pub max_step_penalty: f64,
    pub idle_grace_s: f64,
    pub idle_decay_rate_per_s: f64,
    pub recovery_rate: f64,
    pub suspect_threshold: f64,
    pub quarantine_threshold: f64,
    pub rehab_threshold: f64,
    pub rehab_clean_streak: u32,
}
