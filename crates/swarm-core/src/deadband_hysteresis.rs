//! Symmetric input deadband with continuous rescaling for RC and gimbal axes.

use std::fmt;

#[derive(Debug, Clone, PartialEq)]
pub enum DeadbandError {
    InvalidDeadband(f64),
    InvalidMaxOutput(f64),
    NonFiniteInput(f64),
}

impl fmt::Display for DeadbandError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDeadband(v) => write!(f, "deadband must be in [0.0, 1.0), got {v}"),
            Self::InvalidMaxOutput(v) => write!(f, "max_output must be finite and > 0.0, got {v}"),
            Self::NonFiniteInput(v) => write!(f, "input must be finite, got {v}"),
        }
    }
}

impl std::error::Error for DeadbandError {}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadbandConfig {
    pub deadband: f64,
    pub max_output: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadbandHysteresis {
    config: DeadbandConfig,
}

impl DeadbandHysteresis {
    pub fn new(deadband: f64, max_output: f64) -> Result<Self, DeadbandError> {
        if !deadband.is_finite() || !(0.0..1.0).contains(&deadband) {
            return Err(DeadbandError::InvalidDeadband(deadband));
        }
        if !max_output.is_finite() || max_output <= 0.0 {
            return Err(DeadbandError::InvalidMaxOutput(max_output));
        }
        Ok(Self {
            config: DeadbandConfig {
                deadband,
                max_output,
            },
        })
    }

    pub fn config(&self) -> DeadbandConfig {
        self.config
    }
}

impl DeadbandHysteresis {
    pub fn apply(&self, x: f64) -> Result<f64, DeadbandError> {
        if !x.is_finite() {
            return Err(DeadbandError::NonFiniteInput(x));
        }
        let clamped = x.clamp(-1.0, 1.0);
        let mag = clamped.abs();
        if mag <= self.config.deadband {
            return Ok(0.0);
        }
        let scaled = (mag - self.config.deadband) / (1.0 - self.config.deadband);
        Ok(clamped.signum() * scaled * self.config.max_output)
    }

    pub fn apply_batch(&self, xs: &[f64]) -> Result<Vec<f64>, DeadbandError> {
        xs.iter().map(|&x| self.apply(x)).collect()
    }
}
