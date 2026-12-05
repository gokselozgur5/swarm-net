//! Solar fixed-wing MPPT tracker, irradiance power model, and net energy balance estimator.

/// Errors returned by solar irradiance, MPPT tracking, and energy balance checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolarMpptError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    NegativeValue,
    OutOfRange(&'static str),
    EmptyHorizon,
}

/// Photovoltaic wing array and MPPT power-stage configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarPanelConfig {
    pub area_m2: f64,
    pub efficiency_stc: f64,
    pub temp_coeff_per_c: f64,
    pub ref_temp_c: f64,
    pub mppt_efficiency: f64,
    pub soiling_factor: f64,
}

impl Default for SolarPanelConfig {
    fn default() -> Self {
        Self { area_m2: 0.45, efficiency_stc: 0.22, temp_coeff_per_c: -0.004, ref_temp_c: 25.0, mppt_efficiency: 0.96, soiling_factor: 0.95 }
    }
}

impl SolarPanelConfig {
    /// Validates photovoltaic area, efficiencies, and thermal coefficient bounds.
    pub fn validate(&self) -> Result<(), SolarMpptError> {
        let vals = [self.area_m2, self.efficiency_stc, self.temp_coeff_per_c, self.ref_temp_c, self.mppt_efficiency, self.soiling_factor];
        if vals.iter().any(|v| !v.is_finite()) { return Err(SolarMpptError::NonFiniteInput); }
        let unit_ok = |x: f64| x > 0.0 && x <= 1.0;
        if self.area_m2 <= 0.0 || !unit_ok(self.efficiency_stc) || !unit_ok(self.mppt_efficiency)
            || !unit_ok(self.soiling_factor) || !(-0.05..=0.0).contains(&self.temp_coeff_per_c)
        {
            return Err(SolarMpptError::InvalidConfig("invalid solar panel parameter"));
        }
        Ok(())
    }
}
