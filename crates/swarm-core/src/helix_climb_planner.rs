use std::f64::consts::FRAC_PI_2;

/// Configuration parameters for 3D helical loiter-climb or loiter-descent planning.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HelixClimbConfig {
    pub radius_m: f64,
    pub airspeed_mps: f64,
    pub max_climb_angle_rad: f64,
}

/// A sampled 3D waypoint along a helical loiter trajectory.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HelixWaypoint {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub heading_rad: f64,
}

/// Computed 3D helical loiter-climb or loiter-descent trajectory summary.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HelixClimbPlan {
    pub full_turns: u32,
    pub turn_radius_m: f64,
    pub climb_angle_rad: f64,
    pub vertical_pitch_m: f64,
    pub arc_length_m: f64,
}

/// Validation errors for helical climb planning inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HelixClimbError {
    InvalidRadius,
    InvalidAirspeed,
    InvalidMaxClimbAngle,
    InvalidAltitude,
    InvalidStepCount,
}

impl HelixClimbConfig {
    /// Validates that radius, airspeed, and max climb angle are finite and within physical bounds.
    pub fn validate(&self) -> Result<(), HelixClimbError> {
        if !self.radius_m.is_finite() || self.radius_m <= 0.0 {
            return Err(HelixClimbError::InvalidRadius);
        }
        if !self.airspeed_mps.is_finite() || self.airspeed_mps <= 0.0 {
            return Err(HelixClimbError::InvalidAirspeed);
        }
        if !self.max_climb_angle_rad.is_finite()
            || self.max_climb_angle_rad <= 0.0
            || self.max_climb_angle_rad >= FRAC_PI_2
        {
            return Err(HelixClimbError::InvalidMaxClimbAngle);
        }
        Ok(())
    }
}
