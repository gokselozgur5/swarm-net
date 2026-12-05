//! 3-axis camera gimbal stabilization and ENU target-lock primitives.

use std::f64::consts::{PI, TAU};

/// Errors returned by gimbal stabilization and target-lock operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GimbalStabilizerError {
    NonFiniteInput,
    InvalidConfig(&'static str),
    InvalidDt,
    DegenerateTargetVector,
}

/// Euler angles (radians) in ENU/FLU convention: `roll` (+X), `pitch` (+up), `yaw` (+CCW from East).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct EulerAngles {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
}

impl EulerAngles {
    /// Creates and validates finite Euler angles.
    pub fn new(roll_rad: f64, pitch_rad: f64, yaw_rad: f64) -> Result<Self, GimbalStabilizerError> {
        let angles = Self { roll_rad, pitch_rad, yaw_rad };
        angles.validate()?;
        Ok(angles)
    }

    /// Validates that all Euler angle components are finite.
    pub fn validate(&self) -> Result<(), GimbalStabilizerError> {
        ensure_finite3(self.roll_rad, self.pitch_rad, self.yaw_rad)
    }
}

/// Wraps an angle in radians into `[-PI, PI]`.
pub fn wrap_angle_rad(angle_rad: f64) -> f64 {
    let wrapped = (angle_rad + PI).rem_euclid(TAU) - PI;
    if wrapped == -PI && angle_rad > 0.0 { PI } else { wrapped }
}

fn ensure_finite3(a: f64, b: f64, c: f64) -> Result<(), GimbalStabilizerError> {
    if !a.is_finite() || !b.is_finite() || !c.is_finite() {
        return Err(GimbalStabilizerError::NonFiniteInput);
    }
    Ok(())
}
