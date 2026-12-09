//! RF first Fresnel zone radius, Earth-bulge drop, and 60% clearance margin calculator.

const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;
const EARTH_RADIUS_M: f64 = 6_371_000.0;
const MIN_CLEARANCE_FRACTION: f64 = 0.60;

/// Input parameters for an RF link Fresnel clearance evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FresnelConfig {
    pub frequency_hz: f64,
    pub d1_m: f64,
    pub d2_m: f64,
    pub obstacle_clearance_m: f64,
    pub k_factor: f64,
}

/// Computed Fresnel zone radius, Earth-bulge curvature drop, and clearance margin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FresnelResult {
    pub radius_m: f64,
    pub earth_bulge_m: f64,
    pub required_clearance_m: f64,
    pub effective_clearance_m: f64,
    pub clearance_ratio: f64,
    pub has_60pct_clearance: bool,
}

/// Validation errors for RF Fresnel clearance inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FresnelError {
    InvalidFrequency,
    InvalidDistance,
    InvalidObstacleClearance,
    InvalidKFactor,
}

/// Validates that all Fresnel configuration parameters are finite and within physical bounds.
pub fn validate_config(cfg: &FresnelConfig) -> Result<(), FresnelError> {
    if !cfg.frequency_hz.is_finite() || cfg.frequency_hz <= 0.0 {
        return Err(FresnelError::InvalidFrequency);
    }
    if !cfg.d1_m.is_finite() || cfg.d1_m <= 0.0 || !cfg.d2_m.is_finite() || cfg.d2_m <= 0.0 {
        return Err(FresnelError::InvalidDistance);
    }
    if !cfg.obstacle_clearance_m.is_finite() {
        return Err(FresnelError::InvalidObstacleClearance);
    }
    if !cfg.k_factor.is_finite() || cfg.k_factor <= 0.0 {
        return Err(FresnelError::InvalidKFactor);
    }
    Ok(())
}

/// Computes first Fresnel zone radius, Earth-bulge drop, and 60% clearance margin.
pub fn compute_fresnel_clearance(cfg: &FresnelConfig) -> Result<FresnelResult, FresnelError> {
    validate_config(cfg)?;
    let wavelength_m = SPEED_OF_LIGHT_MPS / cfg.frequency_hz;
    let total_distance_m = cfg.d1_m + cfg.d2_m;
    let radius_m = (wavelength_m * cfg.d1_m * cfg.d2_m / total_distance_m).sqrt();
    let earth_bulge_m = (cfg.d1_m * cfg.d2_m) / (2.0 * cfg.k_factor * EARTH_RADIUS_M);
    let required_clearance_m = MIN_CLEARANCE_FRACTION * radius_m;
    let effective_clearance_m = cfg.obstacle_clearance_m - earth_bulge_m;
    let clearance_ratio = effective_clearance_m / radius_m;
    let has_60pct_clearance = clearance_ratio >= MIN_CLEARANCE_FRACTION;
    Ok(FresnelResult {
        radius_m,
        earth_bulge_m,
        required_clearance_m,
        effective_clearance_m,
        clearance_ratio,
        has_60pct_clearance,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_cfg() -> FresnelConfig {
        FresnelConfig {
            frequency_hz: 2.4e9,
            d1_m: 1_000.0,
            d2_m: 1_000.0,
            obstacle_clearance_m: 10.0,
            k_factor: 4.0 / 3.0,
        }
    }

    #[test]
    fn test_fresnel_midpoint_clearance_pass_and_fail() {
        let res = compute_fresnel_clearance(&base_cfg()).unwrap();
        assert!((res.radius_m - 7.903).abs() < 0.01);
        assert!((res.earth_bulge_m - 0.05886).abs() < 0.001);
        assert!(res.has_60pct_clearance);

        let mut blocked = base_cfg();
        blocked.obstacle_clearance_m = 4.0;
        let blocked_res = compute_fresnel_clearance(&blocked).unwrap();
        assert!(!blocked_res.has_60pct_clearance);
    }

    #[test]
    fn test_fresnel_rejects_invalid_inputs() {
        let mut cfg = base_cfg();
        cfg.frequency_hz = 0.0;
        assert_eq!(
            compute_fresnel_clearance(&cfg),
            Err(FresnelError::InvalidFrequency)
        );

        cfg = base_cfg();
        cfg.d1_m = f64::NAN;
        assert_eq!(
            compute_fresnel_clearance(&cfg),
            Err(FresnelError::InvalidDistance)
        );

        cfg = base_cfg();
        cfg.obstacle_clearance_m = f64::INFINITY;
        assert_eq!(
            compute_fresnel_clearance(&cfg),
            Err(FresnelError::InvalidObstacleClearance)
        );

        cfg = base_cfg();
        cfg.k_factor = -1.0;
        assert_eq!(
            compute_fresnel_clearance(&cfg),
            Err(FresnelError::InvalidKFactor)
        );
    }
}
