//! 3D ADS-B intruder closest-point-of-approach (CPA) tracker and traffic alert classifier.

/// Traffic alert severity level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrafficAlertSeverity {
    Clear,
    TrafficAdvisory,
    ResolutionAdvisory,
}

/// Configuration for cylindrical protection thresholds and lookahead horizon.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CpaConfig {
    pub ta_horizontal_m: f64,
    pub ta_vertical_m: f64,
    pub ra_horizontal_m: f64,
    pub ra_vertical_m: f64,
    pub lookahead_s: f64,
}

impl Default for CpaConfig {
    fn default() -> Self {
        Self {
            ta_horizontal_m: 1500.0,
            ta_vertical_m: 300.0,
            ra_horizontal_m: 500.0,
            ra_vertical_m: 150.0,
            lookahead_s: 60.0,
        }
    }
}

/// Errors returned when validating CPA inputs or configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CpaError {
    NonFiniteInput,
    NonPositiveThreshold,
}

/// Validate a 3D position and velocity vector pair for finite values.
pub fn validate_kinematics(pos: [f64; 3], vel: [f64; 3]) -> Result<(), CpaError> {
    if pos.iter().chain(vel.iter()).all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(CpaError::NonFiniteInput)
    }
}

/// Validate CPA cylinder thresholds and lookahead horizon.
pub fn validate_config(cfg: &CpaConfig) -> Result<(), CpaError> {
    let vals = [
        cfg.ta_horizontal_m,
        cfg.ta_vertical_m,
        cfg.ra_horizontal_m,
        cfg.ra_vertical_m,
        cfg.lookahead_s,
    ];
    if !vals.iter().all(|v| v.is_finite()) {
        return Err(CpaError::NonFiniteInput);
    }
    if !vals.iter().all(|v| *v > 0.0) {
        return Err(CpaError::NonPositiveThreshold);
    }
    Ok(())
}

/// Closest-point-of-approach evaluation result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CpaResult {
    pub time_to_cpa_s: f64,
    pub horizontal_miss_m: f64,
    pub vertical_miss_m: f64,
    pub severity: TrafficAlertSeverity,
}

/// Compute 3D CPA time, horizontal/vertical miss distance, and alert severity.
pub fn evaluate_cpa(
    own_pos: [f64; 3],
    own_vel: [f64; 3],
    intruder_pos: [f64; 3],
    intruder_vel: [f64; 3],
    cfg: &CpaConfig,
) -> Result<CpaResult, CpaError> {
    validate_kinematics(own_pos, own_vel)?;
    validate_kinematics(intruder_pos, intruder_vel)?;
    validate_config(cfg)?;

    let dp = [
        intruder_pos[0] - own_pos[0],
        intruder_pos[1] - own_pos[1],
        intruder_pos[2] - own_pos[2],
    ];
    let dv = [
        intruder_vel[0] - own_vel[0],
        intruder_vel[1] - own_vel[1],
        intruder_vel[2] - own_vel[2],
    ];
    let dv_sq = dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2];
    let raw_t = if dv_sq > 1e-12 {
        -(dp[0] * dv[0] + dp[1] * dv[1] + dp[2] * dv[2]) / dv_sq
    } else {
        0.0
    };
    let t_cpa = raw_t.clamp(0.0, cfg.lookahead_s);
    let rx = dp[0] + dv[0] * t_cpa;
    let ry = dp[1] + dv[1] * t_cpa;
    let rz = dp[2] + dv[2] * t_cpa;
    let h_miss = (rx * rx + ry * ry).sqrt();
    let v_miss = rz.abs();

    let severity = if h_miss <= cfg.ra_horizontal_m && v_miss <= cfg.ra_vertical_m {
        TrafficAlertSeverity::ResolutionAdvisory
    } else if h_miss <= cfg.ta_horizontal_m && v_miss <= cfg.ta_vertical_m {
        TrafficAlertSeverity::TrafficAdvisory
    } else {
        TrafficAlertSeverity::Clear
    };

    Ok(CpaResult {
        time_to_cpa_s: t_cpa,
        horizontal_miss_m: h_miss,
        vertical_miss_m: v_miss,
        severity,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_head_on_resolution_advisory() {
        let cfg = CpaConfig::default();
        let res = evaluate_cpa(
            [0.0, 0.0, 100.0],
            [20.0, 0.0, 0.0],
            [1000.0, 0.0, 100.0],
            [-20.0, 0.0, 0.0],
            &cfg,
        )
        .unwrap();
        assert!((res.time_to_cpa_s - 25.0).abs() < 1e-6);
        assert!(res.horizontal_miss_m < 1e-6);
        assert_eq!(res.severity, TrafficAlertSeverity::ResolutionAdvisory);
    }

    #[test]
    fn test_diverging_traffic_is_clear() {
        let cfg = CpaConfig::default();
        let res = evaluate_cpa(
            [0.0, 0.0, 100.0],
            [-20.0, 0.0, 0.0],
            [2000.0, 0.0, 500.0],
            [20.0, 0.0, 0.0],
            &cfg,
        )
        .unwrap();
        assert_eq!(res.time_to_cpa_s, 0.0);
        assert_eq!(res.severity, TrafficAlertSeverity::Clear);
    }

    #[test]
    fn test_rejects_non_finite_and_non_positive() {
        let mut cfg = CpaConfig::default();
        cfg.ra_horizontal_m = 0.0;
        assert_eq!(
            evaluate_cpa([0.0; 3], [0.0; 3], [1.0; 3], [0.0; 3], &cfg),
            Err(CpaError::NonPositiveThreshold)
        );
        assert_eq!(
            evaluate_cpa(
                [f64::NAN, 0.0, 0.0],
                [0.0; 3],
                [1.0; 3],
                [0.0; 3],
                &CpaConfig::default()
            ),
            Err(CpaError::NonFiniteInput)
        );
    }
}
