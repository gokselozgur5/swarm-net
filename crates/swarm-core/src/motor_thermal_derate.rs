//! Brushless motor lumped-thermal estimator and thrust derating limiter.

/// Errors returned by motor thermal configuration or step updates.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ThermalError {
    /// A numeric input was NaN or infinite.
    NonFiniteInput,
    /// A configuration parameter or time step was out of valid bounds.
    InvalidParameter(&'static str),
}

/// Lumped-thermal and derating configuration for a brushless motor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalConfig {
    pub thermal_capacitance_j_per_k: f64,
    pub thermal_resistance_k_per_w: f64,
    pub copper_resistance_ohm: f64,
    pub temp_coeff_per_k: f64,
    pub t_ref_c: f64,
    pub t_derate_start_c: f64,
    pub t_derate_full_c: f64,
    pub min_derate_factor: f64,
}

impl Default for ThermalConfig {
    fn default() -> Self {
        Self {
            thermal_capacitance_j_per_k: 45.0,
            thermal_resistance_k_per_w: 1.8,
            copper_resistance_ohm: 0.08,
            temp_coeff_per_k: 0.00393,
            t_ref_c: 25.0,
            t_derate_start_c: 90.0,
            t_derate_full_c: 125.0,
            min_derate_factor: 0.2,
        }
    }
}

impl ThermalConfig {
    /// Validate configuration parameters for finiteness and physical bounds.
    pub fn validate(&self) -> Result<(), ThermalError> {
        let vals = [
            self.thermal_capacitance_j_per_k,
            self.thermal_resistance_k_per_w,
            self.copper_resistance_ohm,
            self.temp_coeff_per_k,
            self.t_ref_c,
            self.t_derate_start_c,
            self.t_derate_full_c,
            self.min_derate_factor,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(ThermalError::NonFiniteInput);
        }
        if self.thermal_capacitance_j_per_k <= 0.0 || self.thermal_resistance_k_per_w <= 0.0 {
            return Err(ThermalError::InvalidParameter("thermal_rc_must_be_positive"));
        }
        if self.copper_resistance_ohm < 0.0 || self.temp_coeff_per_k < 0.0 {
            return Err(ThermalError::InvalidParameter("resistance_must_be_non_negative"));
        }
        if self.t_derate_full_c <= self.t_derate_start_c {
            return Err(ThermalError::InvalidParameter("invalid_derate_window"));
        }
        if !(0.0..=1.0).contains(&self.min_derate_factor) {
            return Err(ThermalError::InvalidParameter("min_derate_factor_out_of_range"));
        }
        Ok(())
    }
}
