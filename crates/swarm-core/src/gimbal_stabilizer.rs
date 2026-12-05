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

/// Mechanical limits, slew rates, and lock thresholds for 3-axis gimbal stabilization.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalStabilizerConfig {
    pub max_roll_rad: f64,
    pub min_pitch_rad: f64,
    pub max_pitch_rad: f64,
    pub max_yaw_rad: f64,
    pub max_roll_rate_rad_s: f64,
    pub max_pitch_rate_rad_s: f64,
    pub max_yaw_rate_rad_s: f64,
    pub min_target_range_m: f64,
    pub lock_tolerance_rad: f64,
}

impl Default for GimbalStabilizerConfig {
    fn default() -> Self {
        Self {
            max_roll_rad: std::f64::consts::FRAC_PI_4,
            min_pitch_rad: -std::f64::consts::FRAC_PI_2,
            max_pitch_rad: std::f64::consts::FRAC_PI_6,
            max_yaw_rad: PI,
            max_roll_rate_rad_s: 3.0,
            max_pitch_rate_rad_s: 3.0,
            max_yaw_rate_rad_s: 3.0,
            min_target_range_m: 0.1,
            lock_tolerance_rad: 0.02,
        }
    }
}

impl GimbalStabilizerConfig {
    /// Validates mechanical angle limits, positive slew rates, and thresholds.
    pub fn validate(&self) -> Result<(), GimbalStabilizerError> {
        let vals = [
            self.max_roll_rad, self.min_pitch_rad, self.max_pitch_rad, self.max_yaw_rad,
            self.max_roll_rate_rad_s, self.max_pitch_rate_rad_s, self.max_yaw_rate_rad_s,
            self.min_target_range_m, self.lock_tolerance_rad,
        ];
        if vals.iter().any(|v| !v.is_finite()) { return Err(GimbalStabilizerError::NonFiniteInput); }
        if self.max_roll_rad <= 0.0 || self.max_yaw_rad <= 0.0 || self.min_pitch_rad >= self.max_pitch_rad {
            return Err(GimbalStabilizerError::InvalidConfig("invalid mechanical angle bounds"));
        }
        let rates = [self.max_roll_rate_rad_s, self.max_pitch_rate_rad_s, self.max_yaw_rate_rad_s];
        if rates.iter().any(|&r| r <= 0.0) { return Err(GimbalStabilizerError::InvalidConfig("slew rates must be > 0")); }
        if self.min_target_range_m <= 0.0 || self.lock_tolerance_rad <= 0.0 { return Err(GimbalStabilizerError::InvalidConfig("thresholds must be > 0")); }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
struct Mat3([[f64; 3]; 3]);

impl Mat3 {
    fn from_euler(a: EulerAngles) -> Self {
        let (sr, cr) = a.roll_rad.sin_cos();
        let (sp, cp) = a.pitch_rad.sin_cos();
        let (sy, cy) = a.yaw_rad.sin_cos();
        // R_z(yaw) * R_y(-pitch) * R_x(roll): +pitch noses +X up toward +Z.
        Self([
            [cy * cp, -sy * cr - cy * sp * sr, sy * sr - cy * sp * cr],
            [sy * cp, cy * cr - sy * sp * sr, -cy * sr - sy * sp * cr],
            [sp, cp * sr, cp * cr],
        ])
    }

    fn transpose(self) -> Self {
        let m = self.0;
        Self([[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]])
    }

    fn mul(self, rhs: Self) -> Self {
        let (a, b) = (self.0, rhs.0);
        let mut out = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            }
        }
        Self(out)
    }
}
