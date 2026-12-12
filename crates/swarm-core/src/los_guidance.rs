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

fn components_finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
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
    if !cfg.lookahead_dist.is_finite()
        || cfg.lookahead_dist <= 0.0
        || !cfg.max_accel.is_finite()
        || cfg.max_accel <= 0.0
    {
        return Err(LosError::InvalidConfig(
            "lookahead_dist and max_accel must be positive",
        ));
    }
    if !components_finite(pos)
        || !components_finite(vel)
        || !components_finite(seg_start)
        || !components_finite(seg_end)
    {
        return Err(LosError::InvalidConfig(
            "position, velocity, and segment endpoints must be finite",
        ));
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
            let axis = if v_unit.x.abs() < 0.9 {
                Vec3::new(1.0, 0.0, 0.0)
            } else {
                Vec3::new(0.0, 1.0, 0.0)
            };
            let ortho = axis.sub(v_unit.scale(v_unit.dot(axis)));
            perp = ortho.scale(1.0 / ortho.norm());
        }
    }
    let denom = los_len.max(cfg.lookahead_dist * 0.25);
    Ok(perp
        .scale(2.0 * speed * speed / denom)
        .clamp_norm(cfg.max_accel))
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

/// Computes the 3D True Proportional Navigation intercept acceleration command.
/// Falls back to a pursuit acceleration toward the target clamped to `max_accel`
/// when closing speed is non-positive or pursuer speed is near zero.
pub fn pn_intercept_accel(
    pos: Vec3,
    vel: Vec3,
    target_pos: Vec3,
    target_vel: Vec3,
    cfg: &LosConfig,
) -> Result<Vec3, LosError> {
    if !cfg.nav_gain.is_finite()
        || cfg.nav_gain <= 0.0
        || !cfg.max_accel.is_finite()
        || cfg.max_accel <= 0.0
    {
        return Err(LosError::InvalidConfig(
            "nav_gain and max_accel must be positive",
        ));
    }
    if !components_finite(pos)
        || !components_finite(vel)
        || !components_finite(target_pos)
        || !components_finite(target_vel)
    {
        return Err(LosError::InvalidConfig(
            "pursuer and target position and velocity must be finite",
        ));
    }
    let rel_pos = target_pos.sub(pos);
    let range_sq = rel_pos.dot(rel_pos);
    if range_sq < 1e-12 {
        return Ok(Vec3::default());
    }
    let range = range_sq.sqrt();
    let r_unit = rel_pos.scale(1.0 / range);
    let rel_vel = target_vel.sub(vel);
    let closing_speed = -rel_pos.dot(rel_vel) / range;
    let pursuer_speed = vel.norm();
    if closing_speed <= 1e-9 || pursuer_speed <= 1e-9 {
        let pursuit_vel = r_unit.scale(pursuer_speed.max(cfg.max_accel));
        return Ok(pursuit_vel.sub(vel).clamp_norm(cfg.max_accel));
    }
    let los_rate = cross(rel_pos, rel_vel).scale(1.0 / range_sq);
    let accel = cross(los_rate, r_unit).scale(cfg.nav_gain * closing_speed);
    Ok(accel.clamp_norm(cfg.max_accel))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_cross_track_error_and_degenerate() {
        let a = Vec3::new(0.0, 0.0, 0.0);
        let b = Vec3::new(100.0, 0.0, 0.0);
        let cte = cross_track_error(Vec3::new(25.0, 3.0, 4.0), a, b).unwrap();
        assert!((cte - 5.0).abs() < 1e-9);
        let end_cte = cross_track_error(Vec3::new(103.0, 4.0, 0.0), a, b).unwrap();
        assert!((end_cte - 5.0).abs() < 1e-9);
        assert!(matches!(
            cross_track_error(a, a, a),
            Err(LosError::DegenerateSegment)
        ));
    }

    #[test]
    fn test_l1_tracks_3d_offset_and_zero_on_path() {
        let cfg = LosConfig::default();
        let (a, b) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(200.0, 0.0, 0.0));
        let vel = Vec3::new(10.0, 0.0, 0.0);
        let on_path = l1_guidance_accel(Vec3::new(20.0, 0.0, 0.0), vel, a, b, &cfg).unwrap();
        assert!(on_path.norm() < 1e-9);
        let off_path = l1_guidance_accel(Vec3::new(20.0, -5.0, -4.0), vel, a, b, &cfg).unwrap();
        assert!(off_path.y > 0.0 && off_path.z > 0.0);
        assert!(off_path.norm() <= cfg.max_accel + 1e-9);
    }

    #[test]
    fn test_pn_intercept_lead_and_invalid_config() {
        let cfg = LosConfig::default();
        let p0 = Vec3::default();
        let tp = Vec3::new(100.0, 0.0, 0.0);
        let head_on = pn_intercept_accel(
            p0,
            Vec3::new(10.0, 0.0, 0.0),
            tp,
            Vec3::new(-5.0, 0.0, 0.0),
            &cfg,
        )
        .unwrap();
        assert!(head_on.norm() < 1e-9);
        let lead = pn_intercept_accel(
            p0,
            Vec3::new(10.0, 0.0, 0.0),
            tp,
            Vec3::new(0.0, 5.0, 3.0),
            &cfg,
        )
        .unwrap();
        assert!(lead.y > 0.0 && lead.z > 0.0 && lead.norm() <= cfg.max_accel + 1e-9);
        let bad = LosConfig {
            nav_gain: 0.0,
            ..cfg
        };
        assert!(matches!(
            pn_intercept_accel(p0, p0, tp, p0, &bad),
            Err(LosError::InvalidConfig(_))
        ));
    }

    #[test]
    fn test_pn_intercept_pursuit_fallback_when_non_closing_or_hovering() {
        let cfg = LosConfig::default();
        let p0 = Vec3::default();
        let tp = Vec3::new(100.0, 0.0, 0.0);
        let static_hover = pn_intercept_accel(p0, p0, tp, p0, &cfg).unwrap();
        assert!(static_hover.x > 0.0 && static_hover.norm() <= cfg.max_accel + 1e-9);
        let receding = pn_intercept_accel(
            p0,
            p0,
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(5.0, 0.0, 0.0),
            &cfg,
        )
        .unwrap();
        assert!(receding.x > 0.0 && receding.norm() <= cfg.max_accel + 1e-9);
        let behind = pn_intercept_accel(
            p0,
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(-50.0, 50.0, 0.0),
            p0,
            &cfg,
        )
        .unwrap();
        assert!(behind.x < 0.0 && behind.y > 0.0 && behind.norm() <= cfg.max_accel + 1e-9);
        let opening_crossing =
            pn_intercept_accel(p0, p0, tp, Vec3::new(3.0, 5.0, 0.0), &cfg).unwrap();
        assert!(opening_crossing.x > 0.0 && opening_crossing.norm() <= cfg.max_accel + 1e-9);
    }

    #[test]
    fn test_l1_rejects_non_finite_position_velocity_or_segment() {
        let cfg = LosConfig::default();
        let pos = Vec3::new(0.0, 5.0, 0.0);
        let vel = Vec3::new(12.0, 0.0, 0.0);
        let start = Vec3::new(0.0, 0.0, 0.0);
        let end = Vec3::new(100.0, 0.0, 0.0);
        let nan_pos = l1_guidance_accel(Vec3::new(f64::NAN, 0.0, 0.0), vel, start, end, &cfg);
        assert!(
            matches!(
                nan_pos,
                Err(LosError::InvalidConfig(_)) | Err(LosError::DegenerateSegment)
            ),
            "non-finite position must be rejected, got {nan_pos:?}"
        );
        let nan_vel = l1_guidance_accel(pos, Vec3::new(f64::NAN, 0.0, 0.0), start, end, &cfg);
        assert!(nan_vel.is_err());
        let nan_start = l1_guidance_accel(pos, vel, Vec3::new(f64::NAN, 0.0, 0.0), end, &cfg);
        assert!(nan_start.is_err());
        let nan_end = l1_guidance_accel(pos, vel, start, Vec3::new(0.0, f64::INFINITY, 0.0), &cfg);
        assert!(nan_end.is_err());
        let finite = l1_guidance_accel(pos, vel, start, end, &cfg).unwrap();
        assert!((finite.y + 6.4).abs() < 1e-12);
        assert!(finite.x.abs() < 1e-12 && finite.z.abs() < 1e-12);
    }

    #[test]
    fn test_pn_intercept_rejects_non_finite_position() {
        let cfg = LosConfig::default();
        let pos = Vec3::new(0.0, 0.0, 0.0);
        let vel = Vec3::new(10.0, 0.0, 0.0);
        let target = Vec3::new(100.0, 0.0, 0.0);
        let target_vel = Vec3::new(0.0, 0.0, 0.0);
        let finite = pn_intercept_accel(pos, vel, target, target_vel, &cfg).unwrap();
        assert!(finite.x.abs() < 1e-12 && finite.y.abs() < 1e-12 && finite.z.abs() < 1e-12);
        let nan_target =
            pn_intercept_accel(pos, vel, Vec3::new(f64::NAN, 0.0, 0.0), target_vel, &cfg);
        assert!(
            matches!(nan_target, Err(LosError::InvalidConfig(_))),
            "non-finite target position must be rejected, got {nan_target:?}"
        );
        assert!(
            pn_intercept_accel(Vec3::new(f64::NAN, 0.0, 0.0), vel, target, target_vel, &cfg)
                .is_err()
        );
        assert!(
            pn_intercept_accel(pos, Vec3::new(f64::NAN, 0.0, 0.0), target, target_vel, &cfg)
                .is_err()
        );
        assert!(
            pn_intercept_accel(pos, vel, target, Vec3::new(0.0, f64::INFINITY, 0.0), &cfg).is_err()
        );
    }
}
