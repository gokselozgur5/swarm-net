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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_non_finite_inputs() {
        assert!(DeadbandHysteresis::new(-0.1, 1.0).is_err());
        assert!(DeadbandHysteresis::new(1.0, 1.0).is_err());
        assert!(DeadbandHysteresis::new(f64::NAN, 1.0).is_err());
        assert!(DeadbandHysteresis::new(0.1, 0.0).is_err());
        assert!(DeadbandHysteresis::new(0.1, f64::INFINITY).is_err());
        let db = DeadbandHysteresis::new(0.1, 2.0).unwrap();
        assert!(db.apply(f64::NAN).is_err());
        assert!(db.apply(f64::NEG_INFINITY).is_err());
    }

    #[test]
    fn applies_symmetric_deadband_clamp_and_rescaling() {
        let db = DeadbandHysteresis::new(0.2, 10.0).unwrap();
        assert_eq!(db.apply(0.0).unwrap(), 0.0);
        assert_eq!(db.apply(0.2).unwrap(), 0.0);
        assert_eq!(db.apply(-0.2).unwrap(), 0.0);
        assert!((db.apply(0.6).unwrap() - 5.0).abs() < 1e-12);
        assert!((db.apply(-0.6).unwrap() + 5.0).abs() < 1e-12);
        assert!((db.apply(1.5).unwrap() - 10.0).abs() < 1e-12);
        assert!((db.apply(-1.5).unwrap() + 10.0).abs() < 1e-12);
    }

    #[test]
    fn applies_batch_and_propagates_error() {
        let db = DeadbandHysteresis::new(0.2, 1.0).unwrap();
        let out = db.apply_batch(&[-1.0, 0.0, 0.2, 0.6]).unwrap();
        assert_eq!(out.len(), 4);
        assert!((out[0] + 1.0).abs() < 1e-12);
        assert_eq!(out[1], 0.0);
        assert_eq!(out[2], 0.0);
        assert!((out[3] - 0.5).abs() < 1e-12);
        assert!(db.apply_batch(&[0.5, f64::NAN]).is_err());
    }
}
