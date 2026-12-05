//! RF communications blackout dead-reckoning and rally point fallback.

/// Errors returned by blackout tracking and rally fallback selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlackoutError {
    InvalidConfig,
    InvalidInput,
    NoSafeRallyPoint,
}

/// Current communications phase derived from elapsed blackout duration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlackoutPhase {
    Nominal,
    Degraded,
    Blackout,
}

/// Configuration for blackout thresholds, drift growth, and rally safety margins.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlackoutConfig {
    pub degraded_timeout_s: f64,
    pub blackout_timeout_s: f64,
    pub base_uncertainty_m: f64,
    pub drift_rate_mps: f64,
    pub max_drift_radius_m: f64,
    pub min_rally_clearance_m: f64,
}

impl Default for BlackoutConfig {
    fn default() -> Self {
        Self {
            degraded_timeout_s: 3.0,
            blackout_timeout_s: 10.0,
            base_uncertainty_m: 1.5,
            drift_rate_mps: 0.8,
            max_drift_radius_m: 250.0,
            min_rally_clearance_m: 5.0,
        }
    }
}
