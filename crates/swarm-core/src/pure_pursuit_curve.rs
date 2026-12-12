//! 2D Pure Pursuit curvature and steering-rate path tracker.

/// Configuration for speed-adaptive 2D Pure Pursuit tracking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PurePursuitConfig {
    pub base_lookahead_m: f64,
    pub lookahead_gain_s: f64,
    pub min_lookahead_m: f64,
    pub max_lookahead_m: f64,
    pub max_curvature: f64,
}

impl Default for PurePursuitConfig {
    fn default() -> Self {
        Self {
            base_lookahead_m: 2.0,
            lookahead_gain_s: 0.5,
            min_lookahead_m: 1.0,
            max_lookahead_m: 25.0,
            max_curvature: 1.0,
        }
    }
}

/// Output command from 2D Pure Pursuit tracking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PurePursuitCommand {
    pub curvature_rad_per_m: f64,
    pub yaw_rate_rad_s: f64,
    pub lookahead_point: [f64; 2],
    pub lookahead_distance_m: f64,
}

/// Validation and computation errors for Pure Pursuit tracking.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PurePursuitError {
    EmptyPath,
    InvalidConfig(&'static str),
    InvalidInput(&'static str),
}

/// Compute speed-adaptive lookahead distance clamped to configured bounds.
pub fn adaptive_lookahead(
    speed_mps: f64,
    cfg: &PurePursuitConfig,
) -> Result<f64, PurePursuitError> {
    if !speed_mps.is_finite() || speed_mps < 0.0 {
        return Err(PurePursuitError::InvalidInput(
            "speed must be finite and non-negative",
        ));
    }
    if !cfg.base_lookahead_m.is_finite()
        || !cfg.lookahead_gain_s.is_finite()
        || !cfg.min_lookahead_m.is_finite()
        || !cfg.max_lookahead_m.is_finite()
        || !cfg.max_curvature.is_finite()
        || cfg.min_lookahead_m <= 0.0
        || cfg.max_lookahead_m < cfg.min_lookahead_m
        || cfg.max_curvature <= 0.0
    {
        return Err(PurePursuitError::InvalidConfig(
            "invalid lookahead or curvature bounds",
        ));
    }
    let raw = cfg.base_lookahead_m + cfg.lookahead_gain_s * speed_mps;
    Ok(raw.clamp(cfg.min_lookahead_m, cfg.max_lookahead_m))
}

fn circle_segment_intersection(c: [f64; 2], r: f64, a: [f64; 2], b: [f64; 2]) -> Option<[f64; 2]> {
    let d = [b[0] - a[0], b[1] - a[1]];
    let f = [a[0] - c[0], a[1] - c[1]];
    let aa = d[0] * d[0] + d[1] * d[1];
    if aa <= 1e-12 {
        return None;
    }
    let bb = 2.0 * (f[0] * d[0] + f[1] * d[1]);
    let cc = f[0] * f[0] + f[1] * f[1] - r * r;
    let disc = bb * bb - 4.0 * aa * cc;
    if disc < 0.0 {
        return None;
    }
    let sq = disc.sqrt();
    for t in [(-bb + sq) / (2.0 * aa), (-bb - sq) / (2.0 * aa)] {
        if (0.0..=1.0).contains(&t) {
            return Some([a[0] + t * d[0], a[1] + t * d[1]]);
        }
    }
    None
}

/// Compute 2D Pure Pursuit curvature and yaw-rate command over a polyline path.
pub fn compute_pure_pursuit(
    pos: [f64; 2],
    heading_rad: f64,
    speed_mps: f64,
    path: &[[f64; 2]],
    cfg: &PurePursuitConfig,
) -> Result<PurePursuitCommand, PurePursuitError> {
    if path.is_empty() {
        return Err(PurePursuitError::EmptyPath);
    }
    if !pos[0].is_finite() || !pos[1].is_finite() || !heading_rad.is_finite() {
        return Err(PurePursuitError::InvalidInput("pose must be finite"));
    }
    if path.iter().any(|p| !p[0].is_finite() || !p[1].is_finite()) {
        return Err(PurePursuitError::InvalidInput(
            "path contains non-finite coordinate",
        ));
    }
    let ld = adaptive_lookahead(speed_mps, cfg)?;
    let target = path
        .windows(2)
        .rev()
        .find_map(|w| circle_segment_intersection(pos, ld, w[0], w[1]))
        .unwrap_or(*path.last().unwrap());
    let dx = target[0] - pos[0];
    let dy = target[1] - pos[1];
    let dist_sq = dx * dx + dy * dy;
    let local_y = -heading_rad.sin() * dx + heading_rad.cos() * dy;
    let kappa = if dist_sq <= 1e-12 {
        0.0
    } else {
        (2.0 * local_y / dist_sq).clamp(-cfg.max_curvature, cfg.max_curvature)
    };
    Ok(PurePursuitCommand {
        curvature_rad_per_m: kappa,
        yaw_rate_rad_s: kappa * speed_mps,
        lookahead_point: target,
        lookahead_distance_m: ld,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straight_path_zero_curvature() {
        let cfg = PurePursuitConfig::default();
        let path = [[0.0, 0.0], [10.0, 0.0], [20.0, 0.0]];
        let cmd = compute_pure_pursuit([0.0, 0.0], 0.0, 4.0, &path, &cfg).unwrap();
        assert!((cmd.lookahead_distance_m - 4.0).abs() < 1e-9);
        assert!(cmd.curvature_rad_per_m.abs() < 1e-9);
        assert!((cmd.lookahead_point[0] - 4.0).abs() < 1e-9);
    }

    #[test]
    fn left_offset_produces_positive_curvature_and_yaw_rate() {
        let cfg = PurePursuitConfig::default();
        let path = [[0.0, 2.0], [10.0, 2.0]];
        let cmd = compute_pure_pursuit([0.0, 0.0], 0.0, 4.0, &path, &cfg).unwrap();
        assert!(cmd.curvature_rad_per_m > 0.0);
        assert!(cmd.yaw_rate_rad_s > 0.0);
    }

    #[test]
    fn guards_empty_path_and_invalid_inputs() {
        let cfg = PurePursuitConfig::default();
        assert_eq!(
            compute_pure_pursuit([0.0, 0.0], 0.0, 1.0, &[], &cfg),
            Err(PurePursuitError::EmptyPath)
        );
        assert!(matches!(
            compute_pure_pursuit([f64::NAN, 0.0], 0.0, 1.0, &[[1.0, 0.0]], &cfg),
            Err(PurePursuitError::InvalidInput(_))
        ));
        assert!(matches!(
            compute_pure_pursuit([0.0, 0.0], 0.0, -1.0, &[[1.0, 0.0]], &cfg),
            Err(PurePursuitError::InvalidInput(_))
        ));
    }

    #[test]
    fn rejects_non_finite_config_before_clamp() {
        let path = [[1.0, 0.0]];
        for cfg in [
            PurePursuitConfig {
                max_curvature: f64::NAN,
                ..PurePursuitConfig::default()
            },
            PurePursuitConfig {
                max_lookahead_m: f64::INFINITY,
                ..PurePursuitConfig::default()
            },
            PurePursuitConfig {
                base_lookahead_m: f64::NAN,
                ..PurePursuitConfig::default()
            },
            PurePursuitConfig {
                lookahead_gain_s: f64::NAN,
                ..PurePursuitConfig::default()
            },
        ] {
            assert!(matches!(
                compute_pure_pursuit([0.0, 0.0], 0.0, 1.0, &path, &cfg),
                Err(PurePursuitError::InvalidConfig(_))
            ));
        }
    }
}
