//! 3D Line-of-Sight (L1) path guidance and Proportional Navigation intercept laws.

/// Errors returned by 3D LOS guidance and intercept calculations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LosError {
    /// Guidance configuration parameters are non-positive or non-finite.
    InvalidConfig(&'static str),
    /// Path segment start and end points coincide within numerical tolerance.
    DegenerateSegment,
}

/// Tuning parameters for 3D L1 path following and Proportional Navigation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LosConfig {
    /// L1 lookahead distance along the path segment (meters).
    pub lookahead_dist: f64,
    /// Proportional Navigation gain N (dimensionless, typically 3.0 to 5.0).
    pub nav_gain: f64,
    /// Maximum commanded lateral acceleration magnitude (m/s^2).
    pub max_accel: f64,
}

impl Default for LosConfig {
    fn default() -> Self {
        Self {
            lookahead_dist: 15.0,
            nav_gain: 3.5,
            max_accel: 12.0,
        }
    }
}
