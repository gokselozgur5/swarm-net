//! In-flight magnetic anomaly detection and heading fallback primitives.

use std::f64::consts::FRAC_PI_2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagneticAnomalyError {
    InvalidConfig(&'static str),
    InvalidReference,
    NonFiniteSample,
    NonIncreasingTimestamp,
    ZeroFieldVector,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeadingSource { Magnetometer, GyroDeadReckoning, GnssCourse, SunCompass }

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DetectorStatus { Nominal, Suspect, Rejected }

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagneticReference {
    pub expected_norm: f64,
    pub expected_inclination_rad: f64,
}

impl MagneticReference {
    pub fn from_ned(north: f64, east: f64, down: f64) -> Result<Self, MagneticAnomalyError> {
        if !north.is_finite() || !east.is_finite() || !down.is_finite() {
            return Err(MagneticAnomalyError::InvalidReference);
        }
        let horiz = north.hypot(east);
        let norm = horiz.hypot(down);
        if norm <= 1e-12 { return Err(MagneticAnomalyError::ZeroFieldVector); }
        Ok(Self { expected_norm: norm, expected_inclination_rad: down.atan2(horiz) })
    }

    pub fn validate(&self) -> Result<(), MagneticAnomalyError> {
        if !self.expected_norm.is_finite() || self.expected_norm <= 0.0
            || !self.expected_inclination_rad.is_finite()
            || !(-FRAC_PI_2..=FRAC_PI_2).contains(&self.expected_inclination_rad) {
            return Err(MagneticAnomalyError::InvalidReference);
        }
        Ok(())
    }
}
