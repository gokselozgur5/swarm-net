//! Vertical TCAS resolution advisory solver for manned-aircraft intruders.

/// Vertical resolution advisory issued by the TCAS solver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TcasAdvisory {
    Clear,
    TrafficAdvisory,
    Climb,
    Descend,
    LevelOff,
}

/// Configuration thresholds for TCAS tau and vertical separation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TcasConfig {
    pub tau_ta_s: f64,
    pub tau_ra_s: f64,
    pub dmod_m: f64,
    pub zthr_m: f64,
}

impl Default for TcasConfig {
    fn default() -> Self {
        Self {
            tau_ta_s: 35.0,
            tau_ra_s: 20.0,
            dmod_m: 150.0,
            zthr_m: 100.0,
        }
    }
}

/// Validates that all scalar inputs are finite.
pub fn inputs_are_finite(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}
