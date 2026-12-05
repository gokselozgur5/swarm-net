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

impl Default for TerrainFollowingConfig {
    fn default() -> Self {
        Self {
            target_agl_m: 30.0,
            min_agl_m: 12.0,
            critical_agl_m: 6.0,
            lookahead_distance_m: 80.0,
            lookahead_step_m: 5.0,
            max_climb_rate_mps: 5.0,
            max_descent_rate_mps: 3.0,
            agl_gain: 0.8,
            ridge_safety_margin_m: 5.0,
            radar_max_range_m: 150.0,
        }
    }
}

impl TerrainFollowingConfig {
    /// Validates AGL thresholds, lookahead bounds, and vertical rate limits.
    pub fn validate(&self) -> Result<(), TerrainFollowingError> {
        let pos = [
            self.target_agl_m, self.min_agl_m, self.critical_agl_m,
            self.lookahead_distance_m, self.lookahead_step_m, self.max_climb_rate_mps,
            self.max_descent_rate_mps, self.agl_gain, self.radar_max_range_m,
        ];
        if pos.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(TerrainFollowingError::InvalidConfig("parameters must be positive"));
        }
        if !self.ridge_safety_margin_m.is_finite() || self.ridge_safety_margin_m < 0.0 {
            return Err(TerrainFollowingError::InvalidConfig("margin must be non-negative"));
        }
        if self.critical_agl_m >= self.min_agl_m || self.min_agl_m > self.target_agl_m {
            return Err(TerrainFollowingError::InvalidConfig("invalid AGL hierarchy"));
        }
        if self.lookahead_step_m > self.lookahead_distance_m {
            return Err(TerrainFollowingError::InvalidConfig("step exceeds lookahead"));
        }
        Ok(())
    }
}
