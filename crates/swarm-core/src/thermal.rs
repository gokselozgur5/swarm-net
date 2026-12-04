//! Thermal monitoring and throttling primitives for onboard compute nodes.

/// Errors returned by thermal configuration or sample validation.
#[derive(Debug, Clone, PartialEq)]
pub enum ThermalError {
    /// Threshold ordering or hysteresis configuration is invalid.
    InvalidThresholds,
    /// Temperature reading is NaN or infinite.
    NonFiniteTemperature,
}

/// Discrete thermal severity level.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ThermalLevel {
    Normal,
    Warning,
    Critical,
    Shutdown,
}

/// Thresholds and throttling policy for a thermal monitor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalConfig {
    pub warning_c: f32,
    pub critical_c: f32,
    pub shutdown_c: f32,
    pub hysteresis_c: f32,
    pub warning_throttle: f32,
    pub critical_throttle: f32,
}

impl Default for ThermalConfig {
    fn default() -> Self {
        Self {
            warning_c: 70.0,
            critical_c: 85.0,
            shutdown_c: 95.0,
            hysteresis_c: 3.0,
            warning_throttle: 0.75,
            critical_throttle: 0.35,
        }
    }
}
