//! LiPo battery State-of-Health (SoH), cycle degradation, and internal-resistance estimator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatterySohConfig {
    pub rated_capacity_mah: f64,
    pub nominal_rint_mohm: f64,
    pub eol_soh_threshold: f64,
    pub cycle_fade_rate: f64,
    pub rint_growth_per_cycle: f64,
}

impl Default for BatterySohConfig {
    fn default() -> Self {
        Self {
            rated_capacity_mah: 5000.0,
            nominal_rint_mohm: 12.0,
            eol_soh_threshold: 0.80,
            cycle_fade_rate: 0.0005,
            rint_growth_per_cycle: 0.002,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatterySohEstimate {
    pub soh_capacity: f64,
    pub soh_rint: f64,
    pub soh_combined: f64,
    pub estimated_rint_mohm: f64,
    pub end_of_life: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BatterySohError {
    InvalidConfig(&'static str),
    InvalidInput(&'static str),
}

pub fn validate_finite_non_negative(val: f64, name: &'static str) -> Result<f64, BatterySohError> {
    if !val.is_finite() || val < 0.0 {
        return Err(BatterySohError::InvalidInput(name));
    }
    Ok(val)
}

pub fn validate_finite_positive(val: f64, name: &'static str) -> Result<f64, BatterySohError> {
    if !val.is_finite() || val <= 0.0 {
        return Err(BatterySohError::InvalidConfig(name));
    }
    Ok(val)
}

#[derive(Debug, Clone)]
pub struct BatterySohEstimator {
    config: BatterySohConfig,
}

impl BatterySohEstimator {
    pub fn new(config: BatterySohConfig) -> Result<Self, BatterySohError> {
        validate_finite_positive(config.rated_capacity_mah, "rated_capacity_mah")?;
        validate_finite_positive(config.nominal_rint_mohm, "nominal_rint_mohm")?;
        validate_finite_positive(config.eol_soh_threshold, "eol_soh_threshold")?;
        validate_finite_non_negative(config.cycle_fade_rate, "cycle_fade_rate")?;
        validate_finite_non_negative(config.rint_growth_per_cycle, "rint_growth_per_cycle")?;
        Ok(Self { config })
    }

    pub fn estimate(
        &self,
        measured_capacity_mah: f64,
        measured_rint_mohm: f64,
        cycle_count: f64,
    ) -> Result<BatterySohEstimate, BatterySohError> {
        let cap = validate_finite_non_negative(measured_capacity_mah, "measured_capacity_mah")?;
        let rint = validate_finite_positive(measured_rint_mohm, "measured_rint_mohm")?;
        let cycles = validate_finite_non_negative(cycle_count, "cycle_count")?;

        let cap_ratio = (cap / self.config.rated_capacity_mah).clamp(0.0, 1.0);
        let cycle_factor = (1.0 - self.config.cycle_fade_rate * cycles).clamp(0.0, 1.0);
        let soh_capacity = cap_ratio.min(cycle_factor);

        let expected_rint =
            self.config.nominal_rint_mohm * (1.0 + self.config.rint_growth_per_cycle * cycles);
        let effective_rint = rint.max(expected_rint);
        let soh_rint = (self.config.nominal_rint_mohm / effective_rint).clamp(0.0, 1.0);
        let soh_combined = 0.6 * soh_capacity + 0.4 * soh_rint;

        Ok(BatterySohEstimate {
            soh_capacity,
            soh_rint,
            soh_combined,
            estimated_rint_mohm: effective_rint,
            end_of_life: soh_combined < self.config.eol_soh_threshold,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fresh_battery_soh() {
        let est = BatterySohEstimator::new(BatterySohConfig::default()).unwrap();
        let res = est.estimate(5000.0, 12.0, 0.0).unwrap();
        assert!((res.soh_combined - 1.0).abs() < 1e-9);
        assert!(!res.end_of_life);
    }

    #[test]
    fn test_degraded_battery_eol() {
        let est = BatterySohEstimator::new(BatterySohConfig::default()).unwrap();
        let res = est.estimate(3500.0, 24.0, 300.0).unwrap();
        assert!(res.soh_combined < 0.80);
        assert!(res.end_of_life);
        assert!(res.estimated_rint_mohm >= 24.0);
    }

    #[test]
    fn test_rejects_nan_and_negative_inputs() {
        let est = BatterySohEstimator::new(BatterySohConfig::default()).unwrap();
        assert!(est.estimate(f64::NAN, 12.0, 10.0).is_err());
        assert!(est.estimate(5000.0, -1.0, 10.0).is_err());
        assert!(est.estimate(5000.0, 12.0, f64::INFINITY).is_err());
    }
}
