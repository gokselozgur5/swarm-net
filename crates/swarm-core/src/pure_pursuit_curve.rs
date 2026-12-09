//! 2D Pure Pursuit curvature and steering-rate path tracker.

/// Configuration for speed-adaptive 2D Pure Pursuit tracking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PurePursuitConfig {
    pub base_lookahead_m: f64,
    pub lookahead_gain_s: f64,
    pub min_lookahead_m: f64,
    pub max_lookahead_m: f64,
    pub max_curvature: f64,
}

impl Default for PurePursuitConfig {
    fn default() -> Self {
        Self {
            base_lookahead_m: 2.0,
            lookahead_gain_s: 0.5,
            min_lookahead_m: 1.0,
            max_lookahead_m: 25.0,
            max_curvature: 1.0,
        }
    }
}

/// Output command from 2D Pure Pursuit tracking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PurePursuitCommand {
    pub curvature_rad_per_m: f64,
    pub yaw_rate_rad_s: f64,
    pub lookahead_point: [f64; 2],
    pub lookahead_distance_m: f64,
}

/// Validation and computation errors for Pure Pursuit tracking.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PurePursuitError {
    EmptyPath,
    InvalidConfig(&'static str),
    InvalidInput(&'static str),
}
