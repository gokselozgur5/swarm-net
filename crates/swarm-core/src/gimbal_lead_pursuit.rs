//! 3D moving-target optical gimbal lead-pursuit tracker.

/// Configuration for 3D gimbal lead-pursuit pointing and rate feed-forward.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalLeadConfig {
    pub lead_time_s: f64,
    pub max_rate_rad_s: f64,
    pub min_range_m: f64,
}

impl Default for GimbalLeadConfig {
    fn default() -> Self {
        Self {
            lead_time_s: 0.1,
            max_rate_rad_s: 3.0,
            min_range_m: 1e-3,
        }
    }
}

/// Relative 3D target position and velocity in local NED/ENU Cartesian frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TargetState3d {
    pub pos_m: [f64; 3],
    pub vel_mps: [f64; 3],
}

/// Gimbal pointing angles, feed-forward angular rates, and slant range.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GimbalCommand {
    pub azimuth_rad: f64,
    pub elevation_rad: f64,
    pub azimuth_rate_rad_s: f64,
    pub elevation_rate_rad_s: f64,
    pub slant_range_m: f64,
}

/// Errors returned by [`compute_gimbal_lead_pursuit`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GimbalLeadError {
    NonFiniteInput,
    InvalidConfig,
    ZeroRange,
}

/// Computes 3D gimbal lead-pursuit angles and feed-forward angular rates.
pub fn compute_gimbal_lead_pursuit(
    target: TargetState3d,
    cfg: GimbalLeadConfig,
) -> Result<GimbalCommand, GimbalLeadError> {
    if !cfg.lead_time_s.is_finite()
        || !cfg.max_rate_rad_s.is_finite()
        || !cfg.min_range_m.is_finite()
        || cfg.lead_time_s < 0.0
        || cfg.max_rate_rad_s <= 0.0
        || cfg.min_range_m <= 0.0
    {
        return Err(GimbalLeadError::InvalidConfig);
    }
    if target
        .pos_m
        .iter()
        .chain(target.vel_mps.iter())
        .any(|v| !v.is_finite())
    {
        return Err(GimbalLeadError::NonFiniteInput);
    }
    let px = target.pos_m[0] + target.vel_mps[0] * cfg.lead_time_s;
    let py = target.pos_m[1] + target.vel_mps[1] * cfg.lead_time_s;
    let pz = target.pos_m[2] + target.vel_mps[2] * cfg.lead_time_s;
    let r_xy = px.hypot(py);
    let r = r_xy.hypot(pz);
    if r < cfg.min_range_m {
        return Err(GimbalLeadError::ZeroRange);
    }
    let (vx, vy, vz) = (target.vel_mps[0], target.vel_mps[1], target.vel_mps[2]);
    let (az_rate, el_rate) = if r_xy >= cfg.min_range_m {
        let az_r = (px * vy - py * vx) / (r_xy * r_xy);
        let el_r = (r_xy * vz - pz * (px * vx + py * vy) / r_xy) / (r * r);
        (
            az_r.clamp(-cfg.max_rate_rad_s, cfg.max_rate_rad_s),
            el_r.clamp(-cfg.max_rate_rad_s, cfg.max_rate_rad_s),
        )
    } else {
        (0.0, 0.0)
    };
    Ok(GimbalCommand {
        azimuth_rad: py.atan2(px),
        elevation_rad: pz.atan2(r_xy),
        azimuth_rate_rad_s: az_rate,
        elevation_rate_rad_s: el_rate,
        slant_range_m: r,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stationary_target_points_with_zero_rate() {
        let target = TargetState3d {
            pos_m: [100.0, 0.0, 0.0],
            vel_mps: [0.0; 3],
        };
        let cmd = compute_gimbal_lead_pursuit(target, GimbalLeadConfig::default()).unwrap();
        assert!(cmd.azimuth_rad.abs() < 1e-9);
        assert!(cmd.elevation_rad.abs() < 1e-9);
        assert_eq!(cmd.azimuth_rate_rad_s, 0.0);
        assert_eq!(cmd.elevation_rate_rad_s, 0.0);
        assert!((cmd.slant_range_m - 100.0).abs() < 1e-9);
    }

    #[test]
    fn moving_target_applies_lead_and_rate() {
        let cfg = GimbalLeadConfig {
            lead_time_s: 0.5,
            max_rate_rad_s: 2.0,
            min_range_m: 1e-3,
        };
        let target = TargetState3d {
            pos_m: [100.0, 0.0, 0.0],
            vel_mps: [0.0, 20.0, 10.0],
        };
        let cmd = compute_gimbal_lead_pursuit(target, cfg).unwrap();
        assert!((cmd.azimuth_rad - 10.0_f64.atan2(100.0)).abs() < 1e-9);
        assert!(cmd.azimuth_rate_rad_s > 0.0);
        assert!(cmd.elevation_rate_rad_s > 0.0);
    }

    #[test]
    fn rejects_non_finite_and_zero_range() {
        let cfg = GimbalLeadConfig::default();
        let nan_target = TargetState3d {
            pos_m: [f64::NAN, 1.0, 0.0],
            vel_mps: [0.0; 3],
        };
        assert_eq!(
            compute_gimbal_lead_pursuit(nan_target, cfg),
            Err(GimbalLeadError::NonFiniteInput)
        );
        let zero_target = TargetState3d {
            pos_m: [0.0; 3],
            vel_mps: [0.0; 3],
        };
        assert_eq!(
            compute_gimbal_lead_pursuit(zero_target, cfg),
            Err(GimbalLeadError::ZeroRange)
        );
    }
}
