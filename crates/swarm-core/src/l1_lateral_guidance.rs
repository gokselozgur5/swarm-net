//! Park-Deyst-How nonlinear L1 lateral path-following guidance controller.

use core::f64::consts::PI;

pub const GRAVITY_MPS2: f64 = 9.80665;

/// Errors returned by L1 lateral guidance validation and evaluation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum L1GuidanceError {
    InvalidPeriod,
    InvalidDamping,
    InvalidGroundspeed,
    InvalidBankLimit,
    InvalidLookaheadMin,
    NonFiniteInput,
    DegenerateSegment,
}

/// Configuration for the nonlinear L1 lateral guidance controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct L1GuidanceConfig {
    pub period_sec: f64,
    pub damping: f64,
    pub min_l1_m: f64,
    pub max_bank_rad: f64,
}

impl Default for L1GuidanceConfig {
    fn default() -> Self {
        Self {
            period_sec: 18.0,
            damping: 0.75,
            min_l1_m: 15.0,
            max_bank_rad: PI / 4.0,
        }
    }
}

/// Output command from L1 lateral guidance evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct L1GuidanceCommand {
    pub l1_dist_m: f64,
    pub eta_rad: f64,
    pub lateral_accel_mps2: f64,
    pub bank_angle_rad: f64,
}

/// Validates controller configuration parameters.
pub fn validate_config(cfg: &L1GuidanceConfig) -> Result<(), L1GuidanceError> {
    if !cfg.period_sec.is_finite() || cfg.period_sec <= 0.0 {
        return Err(L1GuidanceError::InvalidPeriod);
    }
    if !cfg.damping.is_finite() || cfg.damping <= 0.0 {
        return Err(L1GuidanceError::InvalidDamping);
    }
    if !cfg.min_l1_m.is_finite() || cfg.min_l1_m <= 0.0 {
        return Err(L1GuidanceError::InvalidLookaheadMin);
    }
    if !cfg.max_bank_rad.is_finite() || cfg.max_bank_rad <= 0.0 || cfg.max_bank_rad >= PI / 2.0 {
        return Err(L1GuidanceError::InvalidBankLimit);
    }
    Ok(())
}

/// Computes the adaptive L1 lookahead distance from groundspeed, period, and damping.
pub fn compute_l1_distance(
    cfg: &L1GuidanceConfig,
    groundspeed_mps: f64,
) -> Result<f64, L1GuidanceError> {
    validate_config(cfg)?;
    if !groundspeed_mps.is_finite() || groundspeed_mps <= 0.0 {
        return Err(L1GuidanceError::InvalidGroundspeed);
    }
    let l1_raw = (cfg.damping * cfg.period_sec / PI) * groundspeed_mps;
    Ok(l1_raw.max(cfg.min_l1_m))
}

/// Computes Park-Deyst-How nonlinear L1 lateral acceleration and clamped bank angle.
pub fn compute_l1_guidance(
    cfg: &L1GuidanceConfig,
    pos: [f64; 2],
    vel: [f64; 2],
    wp_a: [f64; 2],
    wp_b: [f64; 2],
) -> Result<L1GuidanceCommand, L1GuidanceError> {
    for v in [
        pos[0], pos[1], vel[0], vel[1], wp_a[0], wp_a[1], wp_b[0], wp_b[1],
    ] {
        if !v.is_finite() {
            return Err(L1GuidanceError::NonFiniteInput);
        }
    }
    let speed = vel[0].hypot(vel[1]);
    let l1_dist_m = compute_l1_distance(cfg, speed)?;
    let seg_x = wp_b[0] - wp_a[0];
    let seg_y = wp_b[1] - wp_a[1];
    let seg_len = seg_x.hypot(seg_y);
    if seg_len <= 1e-9 {
        return Err(L1GuidanceError::DegenerateSegment);
    }
    let ux = seg_x / seg_len;
    let uy = seg_y / seg_len;
    let rel_x = pos[0] - wp_a[0];
    let rel_y = pos[1] - wp_a[1];
    let along = (rel_x * ux + rel_y * uy).clamp(0.0, seg_len);
    let proj_x = wp_a[0] + along * ux;
    let proj_y = wp_a[1] + along * uy;
    let xtrack_sq = (pos[0] - proj_x).powi(2) + (pos[1] - proj_y).powi(2);
    let ahead = (l1_dist_m * l1_dist_m - xtrack_sq).max(0.0).sqrt();
    let target_x = proj_x + ahead * ux;
    let target_y = proj_y + ahead * uy;
    let l1_vec_x = target_x - pos[0];
    let l1_vec_y = target_y - pos[1];
    let cross = vel[0] * l1_vec_y - vel[1] * l1_vec_x;
    let dot = vel[0] * l1_vec_x + vel[1] * l1_vec_y;
    let eta_rad = cross.atan2(dot).clamp(-PI / 2.0, PI / 2.0);
    let k_l1 = 2.0 * speed * speed / l1_dist_m;
    let lateral_accel_mps2 = k_l1 * eta_rad.sin();
    let bank_raw = (lateral_accel_mps2 / GRAVITY_MPS2).atan();
    let bank_angle_rad = bank_raw.clamp(-cfg.max_bank_rad, cfg.max_bank_rad);
    Ok(L1GuidanceCommand {
        l1_dist_m,
        eta_rad,
        lateral_accel_mps2,
        bank_angle_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn on_track_produces_zero_lateral_accel_and_bank() {
        let cfg = L1GuidanceConfig::default();
        let cmd =
            compute_l1_guidance(&cfg, [50.0, 0.0], [20.0, 0.0], [0.0, 0.0], [500.0, 0.0]).unwrap();
        assert!(cmd.eta_rad.abs() < 1e-9);
        assert!(cmd.lateral_accel_mps2.abs() < 1e-9);
        assert!(cmd.bank_angle_rad.abs() < 1e-9);
    }

    #[test]
    fn cross_track_offset_steers_toward_path_and_clamps_bank() {
        let cfg = L1GuidanceConfig {
            max_bank_rad: 0.35,
            ..L1GuidanceConfig::default()
        };
        let cmd = compute_l1_guidance(&cfg, [50.0, -80.0], [25.0, 0.0], [0.0, 0.0], [500.0, 0.0])
            .unwrap();
        assert!(cmd.eta_rad > 0.0);
        assert!(cmd.lateral_accel_mps2 > 0.0);
        assert!((cmd.bank_angle_rad - 0.35).abs() < 1e-9);
    }

    #[test]
    fn rejects_invalid_config_and_non_positive_groundspeed() {
        let bad_period = L1GuidanceConfig {
            period_sec: 0.0,
            ..L1GuidanceConfig::default()
        };
        assert_eq!(
            compute_l1_distance(&bad_period, 15.0),
            Err(L1GuidanceError::InvalidPeriod)
        );
        let cfg = L1GuidanceConfig::default();
        assert_eq!(
            compute_l1_distance(&cfg, 0.0),
            Err(L1GuidanceError::InvalidGroundspeed)
        );
        assert_eq!(
            compute_l1_guidance(&cfg, [f64::NAN, 0.0], [15.0, 0.0], [0.0, 0.0], [10.0, 0.0]),
            Err(L1GuidanceError::NonFiniteInput)
        );
    }
}
