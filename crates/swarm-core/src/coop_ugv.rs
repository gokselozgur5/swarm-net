//! Cooperative UAV-UGV rendezvous and handoff coordination primitives.

/// Operational state of a cooperative UAV-UGV pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoopState {
    Idle,
    Approaching,
    Aligned,
    Docked,
    Aborted,
}

/// Error returned by cooperative rendezvous validation or evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoopError {
    InvalidTolerance,
    NonFiniteInput,
    SpeedExceeded,
}

/// Configuration for UAV-UGV cooperative rendezvous tolerances.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoopConfig {
    pub max_horizontal_err_m: f64,
    pub max_altitude_err_m: f64,
    pub max_relative_speed_mps: f64,
}

impl Default for CoopConfig {
    fn default() -> Self {
        Self {
            max_horizontal_err_m: 1.5,
            max_altitude_err_m: 0.8,
            max_relative_speed_mps: 2.0,
        }
    }
}
