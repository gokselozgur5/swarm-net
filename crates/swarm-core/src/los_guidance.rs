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

/// Computes the 3D L1 lateral acceleration command to track segment `[seg_start, seg_end]`.
pub fn l1_guidance_accel(
    pos: Vec3,
    vel: Vec3,
    seg_start: Vec3,
    seg_end: Vec3,
    cfg: &LosConfig,
) -> Result<Vec3, LosError> {
    if !cfg.lookahead_dist.is_finite() || cfg.lookahead_dist <= 0.0
        || !cfg.max_accel.is_finite() || cfg.max_accel <= 0.0
    {
        return Err(LosError::InvalidConfig("lookahead_dist and max_accel must be positive"));
    }
    let (closest, seg_unit, proj_dist, seg_len) = project_on_segment(pos, seg_start, seg_end)?;
    let cte = pos.sub(closest).norm();
    let along = if cte < cfg.lookahead_dist {
        (cfg.lookahead_dist * cfg.lookahead_dist - cte * cte).sqrt()
    } else {
        0.0
    };
    let l1_point = seg_start.add(seg_unit.scale((proj_dist + along).min(seg_len)));
    let los = l1_point.sub(pos);
    let (los_len, speed) = (los.norm(), vel.norm());
    if los_len < 1e-9 || speed < 1e-9 {
        return Ok(Vec3::default());
    }
    let (v_unit, los_unit) = (vel.scale(1.0 / speed), los.scale(1.0 / los_len));
    let cos_eta = v_unit.dot(los_unit);
    let mut perp = los_unit.sub(v_unit.scale(cos_eta));
    let perp_norm = perp.norm();
    if cos_eta < 0.0 {
        if perp_norm > 1e-9 {
            perp = perp.scale(1.0 / perp_norm);
        } else {
            let axis = if v_unit.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
            let ortho = axis.sub(v_unit.scale(v_unit.dot(axis)));
            perp = ortho.scale(1.0 / ortho.norm());
        }
    }
    let denom = los_len.max(cfg.lookahead_dist * 0.25);
    Ok(perp.scale(2.0 * speed * speed / denom).clamp_norm(cfg.max_accel))
}
