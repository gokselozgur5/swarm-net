//! Centripetal 3D Catmull-Rom waypoint-interpolating spline evaluator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SplineError {
    InvalidAlpha,
    OutOfRangeT,
    NonFiniteInput,
    InsufficientWaypoints,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatmullRomConfig {
    pub alpha: f64,
}

impl Default for CatmullRomConfig {
    fn default() -> Self {
        Self { alpha: 0.5 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SplineSample {
    pub position: [f64; 3],
    pub tangent: [f64; 3],
}

pub fn validate_point(p: [f64; 3]) -> Result<(), SplineError> {
    if p.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(SplineError::NonFiniteInput)
    }
}

pub fn validate_config(cfg: CatmullRomConfig) -> Result<(), SplineError> {
    if cfg.alpha.is_finite() && (0.0..=1.0).contains(&cfg.alpha) {
        Ok(())
    } else {
        Err(SplineError::InvalidAlpha)
    }
}

pub fn validate_t(t: f64) -> Result<(), SplineError> {
    if t.is_finite() && (0.0..=1.0).contains(&t) {
        Ok(())
    } else {
        Err(SplineError::OutOfRangeT)
    }
}
