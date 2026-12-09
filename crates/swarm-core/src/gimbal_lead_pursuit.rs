//! 3D moving-target optical gimbal lead-pursuit tracker.

/// Configuration for 3D gimbal lead-pursuit pointing and rate feed-forward.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalLeadConfig {
    pub lead_time_s: f64,
    pub max_rate_rad_s: f64,
    pub min_range_m: f64,
}

impl Default for GimbalLeadConfig {
    fn default() -> Self {
        Self {
            lead_time_s: 0.1,
            max_rate_rad_s: 3.0,
            min_range_m: 1e-3,
        }
    }
}

/// Relative 3D target position and velocity in local NED/ENU Cartesian frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TargetState3d {
    pub pos_m: [f64; 3],
    pub vel_mps: [f64; 3],
}

/// Gimbal pointing angles, feed-forward angular rates, and slant range.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalCommand {
    pub azimuth_rad: f64,
    pub elevation_rad: f64,
    pub azimuth_rate_rad_s: f64,
    pub elevation_rate_rad_s: f64,
    pub slant_range_m: f64,
}

/// Errors returned by [`compute_gimbal_lead_pursuit`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GimbalLeadError {
    NonFiniteInput,
    InvalidConfig,
    ZeroRange,
}
