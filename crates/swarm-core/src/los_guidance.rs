//! 3D Line-of-Sight (L1) path guidance and Proportional Navigation intercept laws.

use crate::vec3::Vec3;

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

fn project_on_segment(
    pos: Vec3,
    seg_start: Vec3,
    seg_end: Vec3,
) -> Result<(Vec3, Vec3, f64, f64), LosError> {
    let seg = seg_end.sub(seg_start);
    let seg_len = seg.norm();
    if seg_len < 1e-9 || !seg_len.is_finite() {
        return Err(LosError::DegenerateSegment);
    }
    let seg_unit = seg.scale(1.0 / seg_len);
    let proj_dist = pos.sub(seg_start).dot(seg_unit).clamp(0.0, seg_len);
    let closest = seg_start.add(seg_unit.scale(proj_dist));
    Ok((closest, seg_unit, proj_dist, seg_len))
}

/// Computes the Euclidean cross-track error from `pos` to segment `[seg_start, seg_end]`.
pub fn cross_track_error(pos: Vec3, seg_start: Vec3, seg_end: Vec3) -> Result<f64, LosError> {
    let (closest, _, _, _) = project_on_segment(pos, seg_start, seg_end)?;
    Ok(pos.sub(closest).norm())
}
