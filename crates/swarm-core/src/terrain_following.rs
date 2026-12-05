//! AGL terrain-following radar and ridge clearance controller.

use crate::terrain::TerrainGrid;
use crate::vec3::Vec3;

/// Errors returned by terrain-following validation and control steps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TerrainFollowingError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    EmptyProfile,
    InvalidProfile,
    OutOfEnvelope,
}

/// Clearance classification relative to configured AGL thresholds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClearanceStatus {
    Nominal,
    ClimbAdvisory,
    RidgeWarning,
    CriticalFloor,
}

/// Tuning and safety envelope parameters for terrain-following control.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainFollowingConfig {
    pub target_agl_m: f64,
    pub min_agl_m: f64,
    pub critical_agl_m: f64,
    pub lookahead_distance_m: f64,
    pub lookahead_step_m: f64,
    pub max_climb_rate_mps: f64,
    pub max_descent_rate_mps: f64,
    pub agl_gain: f64,
    pub ridge_safety_margin_m: f64,
    pub radar_max_range_m: f64,
}
