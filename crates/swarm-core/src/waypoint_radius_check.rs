//! 3D cylindrical/spherical waypoint acceptance-radius checker.

/// Geometry mode for waypoint acceptance checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RadiusMode {
    Spherical,
    Cylindrical,
}

/// Configuration for waypoint acceptance-radius and dwell-hold checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WaypointRadiusConfig {
    pub mode: RadiusMode,
    pub horizontal_radius_m: f64,
    pub vertical_radius_m: f64,
    pub dwell_time_s: f64,
}

/// Validation errors for [`WaypointRadiusConfig`] and inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaypointRadiusError {
    InvalidRadius,
    NegativeDwellTime,
    NonFiniteInput,
}

impl WaypointRadiusConfig {
    /// Validate configuration parameters.
    pub fn validate(&self) -> Result<(), WaypointRadiusError> {
        if !self.horizontal_radius_m.is_finite()
            || !self.vertical_radius_m.is_finite()
            || self.horizontal_radius_m <= 0.0
            || self.vertical_radius_m <= 0.0
        {
            return Err(WaypointRadiusError::InvalidRadius);
        }
        if !self.dwell_time_s.is_finite() || self.dwell_time_s < 0.0 {
            return Err(WaypointRadiusError::NegativeDwellTime);
        }
        Ok(())
    }
}
