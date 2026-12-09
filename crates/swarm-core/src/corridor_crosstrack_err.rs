//! 3D waypoint-segment signed cross-track error and corridor breach detector.

/// 3D position in local ENU/NED Cartesian meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3D {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Corridor geometry limits in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CorridorConfig {
    pub max_horizontal_m: f64,
    pub max_vertical_m: f64,
}

/// Validation errors for 3D cross-track evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CorridorError {
    NonFiniteInput,
    ZeroLengthSegment,
    InvalidConfig,
}

/// Cross-track projection and breach result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrossTrackResult {
    pub along_track_ratio: f64,
    pub horizontal_cte_m: f64,
    pub vertical_cte_m: f64,
    pub breach: bool,
}

pub(crate) fn validate_point(p: Point3D) -> Result<(), CorridorError> {
    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
        Ok(())
    } else {
        Err(CorridorError::NonFiniteInput)
    }
}

pub(crate) fn validate_config(cfg: CorridorConfig) -> Result<(), CorridorError> {
    if !cfg.max_horizontal_m.is_finite() || !cfg.max_vertical_m.is_finite() {
        return Err(CorridorError::NonFiniteInput);
    }
    if cfg.max_horizontal_m <= 0.0 || cfg.max_vertical_m <= 0.0 {
        return Err(CorridorError::InvalidConfig);
    }
    Ok(())
}
