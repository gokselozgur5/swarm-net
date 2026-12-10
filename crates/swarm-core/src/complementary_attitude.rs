/// Configuration for the adaptive 1G-gated complementary attitude filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ComplementaryAttitudeConfig {
    pub alpha: f64,
    pub gravity: f64,
    pub accel_gate_g: f64,
}

impl Default for ComplementaryAttitudeConfig {
    fn default() -> Self {
        Self {
            alpha: 0.98,
            gravity: 9.80665,
            accel_gate_g: 0.25,
        }
    }
}

/// Roll and pitch angles in radians.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AttitudeState {
    pub roll: f64,
    pub pitch: f64,
}

/// Validation and runtime errors for the complementary attitude filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ComplementaryAttitudeError {
    InvalidAlpha,
    InvalidGravity,
    InvalidGate,
    NonPositiveDt,
    NonFiniteInput,
}

/// First-order gyro and accelerometer complementary roll/pitch filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ComplementaryAttitudeFilter {
    pub(crate) config: ComplementaryAttitudeConfig,
    pub(crate) state: AttitudeState,
    pub(crate) initialized: bool,
}

impl ComplementaryAttitudeFilter {
    /// Creates a new filter after validating configuration bounds.
    pub fn new(config: ComplementaryAttitudeConfig) -> Result<Self, ComplementaryAttitudeError> {
        if !config.alpha.is_finite() || !(0.0..=1.0).contains(&config.alpha) {
            return Err(ComplementaryAttitudeError::InvalidAlpha);
        }
        if !config.gravity.is_finite() || config.gravity <= 0.0 {
            return Err(ComplementaryAttitudeError::InvalidGravity);
        }
        if !config.accel_gate_g.is_finite() || config.accel_gate_g <= 0.0 {
            return Err(ComplementaryAttitudeError::InvalidGate);
        }
        Ok(Self {
            config,
            state: AttitudeState::default(),
            initialized: false,
        })
    }
}
