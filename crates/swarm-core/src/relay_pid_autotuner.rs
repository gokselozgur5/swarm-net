//! Astrom-Hagglund relay-feedback PID autotuner.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TuningRule {
    ZieglerNichols,
    TyreusLuyben,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayConfig {
    pub relay_amplitude: f64,
    pub hysteresis: f64,
    pub min_cycles: usize,
    pub rule: TuningRule,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidGains {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub ku: f64,
    pub tu: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutotuneError {
    InvalidConfig,
    InsufficientCycles,
    ZeroAmplitude,
}

impl RelayConfig {
    pub fn validate(&self) -> Result<(), AutotuneError> {
        if !self.relay_amplitude.is_finite()
            || self.relay_amplitude <= 0.0
            || !self.hysteresis.is_finite()
            || self.hysteresis < 0.0
            || self.min_cycles == 0
        {
            return Err(AutotuneError::InvalidConfig);
        }
        Ok(())
    }
}
