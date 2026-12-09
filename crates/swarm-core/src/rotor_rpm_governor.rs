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

    /// Advances the closed-loop RPM governor by `dt` seconds and returns clamped throttle.
    pub fn step(
        &mut self,
        target_rpm: f64,
        measured_rpm: f64,
        base_throttle: f64,
        dt: f64,
    ) -> Result<f64, GovernorError> {
        if !target_rpm.is_finite() || !measured_rpm.is_finite() || !base_throttle.is_finite() {
            return Err(GovernorError::NonFiniteInput);
        }
        if !dt.is_finite() || dt <= 0.0 {
            return Err(GovernorError::InvalidDt);
        }
        let error = target_rpm - measured_rpm;
        let next_integral = self.integral + error * dt;
        let candidate = base_throttle + self.config.kp * error + self.config.ki * next_integral;
        let saturating_high = candidate > self.config.max_throttle && error > 0.0;
        let saturating_low = candidate < self.config.min_throttle && error < 0.0;
        if !saturating_high && !saturating_low {
            self.integral = next_integral;
        }
        let raw = base_throttle + self.config.kp * error + self.config.ki * self.integral;
        let max_delta = self.config.max_slew_per_sec * dt;
        let slewed = raw.clamp(
            self.last_throttle - max_delta,
            self.last_throttle + max_delta,
        );
        self.last_throttle = slewed.clamp(self.config.min_throttle, self.config.max_throttle);
        Ok(self.last_throttle)
    }

    /// Returns the current integrator state.
    pub fn integral(&self) -> f64 {
        self.integral
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> GovernorConfig {
        GovernorConfig {
            kp: 0.01,
            ki: 0.005,
            min_throttle: 0.1,
            max_throttle: 1.0,
            max_slew_per_sec: 0.5,
        }
    }

    #[test]
    fn rejects_invalid_config_and_inputs() {
        assert_eq!(
            RotorRpmGovernor::new(GovernorConfig { kp: -1.0, ..cfg() }, 0.5),
            Err(GovernorError::InvalidConfig)
        );
        let mut gov = RotorRpmGovernor::new(cfg(), 0.5).unwrap();
        assert_eq!(
            gov.step(f64::NAN, 100.0, 0.5, 0.1),
            Err(GovernorError::NonFiniteInput)
        );
        assert_eq!(
            gov.step(100.0, 90.0, 0.5, 0.0),
            Err(GovernorError::InvalidDt)
        );
    }

    #[test]
    fn enforces_slew_rate_and_anti_windup() {
        let mut gov = RotorRpmGovernor::new(cfg(), 0.2).unwrap();
        let out = gov.step(2000.0, 1000.0, 0.2, 0.1).unwrap();
        assert!((out - 0.25).abs() < 1e-9);
        for _ in 0..20 {
            gov.step(2000.0, 1000.0, 0.9, 0.1).unwrap();
        }
        assert!(gov.integral() <= 0.1);
    }
}
