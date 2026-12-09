//! Endpoint-preserving 2D/3D waypoint path smoother.

/// A 3D waypoint (use `z = 0.0` for 2D paths).
pub type Waypoint = [f64; 3];

/// Supported spline smoothing algorithms.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SplineMethod {
    Chaikin,
    CatmullRom,
}

/// Configuration for [`smooth_waypoints`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SmootherConfig {
    pub method: SplineMethod,
    pub iterations: usize,
    pub subdivisions: usize,
    pub max_turn_rad: f64,
}

impl Default for SmootherConfig {
    fn default() -> Self {
        Self {
            method: SplineMethod::Chaikin,
            iterations: 2,
            subdivisions: 4,
            max_turn_rad: std::f64::consts::FRAC_PI_4,
        }
    }
}

/// Validation errors for waypoint smoothing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmootherError {
    NonFiniteCoordinate,
    InvalidConfig,
}

pub(crate) fn validate_inputs(
    waypoints: &[Waypoint],
    cfg: &SmootherConfig,
) -> Result<(), SmootherError> {
    if !cfg.max_turn_rad.is_finite() || cfg.max_turn_rad <= 0.0 {
        return Err(SmootherError::InvalidConfig);
    }
    for wp in waypoints {
        if !wp[0].is_finite() || !wp[1].is_finite() || !wp[2].is_finite() {
            return Err(SmootherError::NonFiniteCoordinate);
        }
    }
    Ok(())
}
