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

/// Evaluates 3D signed cross-track error and corridor breach against segment `a -> b`.
pub fn evaluate_corridor(
    pos: Point3D,
    a: Point3D,
    b: Point3D,
    cfg: CorridorConfig,
) -> Result<CrossTrackResult, CorridorError> {
    validate_point(pos)?;
    validate_point(a)?;
    validate_point(b)?;
    validate_config(cfg)?;

    let (dx, dy, dz) = (b.x - a.x, b.y - a.y, b.z - a.z);
    let seg_len_sq = dx * dx + dy * dy + dz * dz;
    if seg_len_sq <= 1e-18 {
        return Err(CorridorError::ZeroLengthSegment);
    }

    let t = ((pos.x - a.x) * dx + (pos.y - a.y) * dy + (pos.z - a.z) * dz) / seg_len_sq;
    let ratio = t.clamp(0.0, 1.0);
    let (cx, cy, cz) = (a.x + ratio * dx, a.y + ratio * dy, a.z + ratio * dz);
    let (ex, ey, ez) = (pos.x - cx, pos.y - cy, pos.z - cz);

    let h_len = dx.hypot(dy);
    let horizontal_cte_m = if h_len > 1e-12 {
        (dx * ey - dy * ex) / h_len
    } else {
        ex.hypot(ey)
    };
    let vertical_cte_m = ez;
    let breach = horizontal_cte_m.abs() > cfg.max_horizontal_m
        || vertical_cte_m.abs() > cfg.max_vertical_m;

    Ok(CrossTrackResult {
        along_track_ratio: ratio,
        horizontal_cte_m,
        vertical_cte_m,
        breach,
    })
}
