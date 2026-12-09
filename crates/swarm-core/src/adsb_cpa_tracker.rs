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
