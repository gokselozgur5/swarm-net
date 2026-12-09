//! Closed-loop ESC rotor RPM droop compensator with slew-rate limit and anti-windup.

/// Configuration for the closed-loop rotor RPM governor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GovernorConfig {
    pub kp: f64,
    pub ki: f64,
    pub min_throttle: f64,
    pub max_throttle: f64,
    pub max_slew_per_sec: f64,
}

/// Errors returned by governor configuration or step inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GovernorError {
    InvalidConfig,
    NonFiniteInput,
    InvalidDt,
}

/// Closed-loop PI rotor RPM governor with slew-rate limit and anti-windup.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RotorRpmGovernor {
    config: GovernorConfig,
    integral: f64,
    last_throttle: f64,
}

impl RotorRpmGovernor {
    /// Creates a new governor after validating configuration parameters.
    pub fn new(config: GovernorConfig, initial_throttle: f64) -> Result<Self, GovernorError> {
        let ok = config.kp.is_finite()
            && config.kp >= 0.0
            && config.ki.is_finite()
            && config.ki >= 0.0
            && config.min_throttle.is_finite()
            && config.max_throttle.is_finite()
            && config.min_throttle <= config.max_throttle
            && config.max_slew_per_sec.is_finite()
            && config.max_slew_per_sec >= 0.0
            && initial_throttle.is_finite();
        if !ok {
            return Err(GovernorError::InvalidConfig);
        }
        Ok(Self {
            config,
            integral: 0.0,
            last_throttle: initial_throttle.clamp(config.min_throttle, config.max_throttle),
        })
    }

    /// Resets integrator state and sets the last throttle output.
    pub fn reset(&mut self, throttle: f64) -> Result<(), GovernorError> {
        if !throttle.is_finite() {
            return Err(GovernorError::NonFiniteInput);
        }
        self.integral = 0.0;
        self.last_throttle = throttle.clamp(self.config.min_throttle, self.config.max_throttle);
        Ok(())
    }
}
