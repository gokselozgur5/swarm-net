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
            return Err(ThermalError::InvalidParameter(
                "thermal_rc_must_be_positive",
            ));
        }
        if self.copper_resistance_ohm < 0.0 || self.temp_coeff_per_k < 0.0 {
            return Err(ThermalError::InvalidParameter(
                "resistance_must_be_non_negative",
            ));
        }
        if self.t_derate_full_c <= self.t_derate_start_c {
            return Err(ThermalError::InvalidParameter("invalid_derate_window"));
        }
        if !(0.0..=1.0).contains(&self.min_derate_factor) {
            return Err(ThermalError::InvalidParameter(
                "min_derate_factor_out_of_range",
            ));
        }
        Ok(())
    }
}

/// Lumped-thermal motor estimator and smooth thrust derating limiter.
#[derive(Debug, Clone, PartialEq)]
pub struct MotorThermalModel {
    config: ThermalConfig,
    temp_c: f64,
}

impl MotorThermalModel {
    /// Create a new thermal model initialized at `initial_temp_c`.
    pub fn new(config: ThermalConfig, initial_temp_c: f64) -> Result<Self, ThermalError> {
        config.validate()?;
        if !initial_temp_c.is_finite() {
            return Err(ThermalError::NonFiniteInput);
        }
        Ok(Self {
            config,
            temp_c: initial_temp_c,
        })
    }

    /// Current estimated winding temperature in Celsius.
    pub fn temp_c(&self) -> f64 {
        self.temp_c
    }

    /// Compute smoothstep derating factor in `[min_derate_factor, 1.0]`.
    pub fn derate_factor(&self) -> f64 {
        let t0 = self.config.t_derate_start_c;
        let t1 = self.config.t_derate_full_c;
        if self.temp_c <= t0 {
            return 1.0;
        }
        if self.temp_c >= t1 {
            return self.config.min_derate_factor;
        }
        let u = (self.temp_c - t0) / (t1 - t0);
        let smooth = u * u * (3.0 - 2.0 * u);
        1.0 - smooth * (1.0 - self.config.min_derate_factor)
    }

    /// Advance the thermal state by `dt_s` seconds and return limited thrust.
    pub fn step(
        &mut self,
        current_a: f64,
        ambient_c: f64,
        dt_s: f64,
        thrust_cmd: f64,
    ) -> Result<f64, ThermalError> {
        if ![current_a, ambient_c, dt_s, thrust_cmd]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(ThermalError::NonFiniteInput);
        }
        if dt_s < 0.0 {
            return Err(ThermalError::InvalidParameter("dt_s_must_be_non_negative"));
        }
        let r_eff = self.config.copper_resistance_ohm
            * (1.0 + self.config.temp_coeff_per_k * (self.temp_c - self.config.t_ref_c)).max(0.0);
        let p_loss = current_a * current_a * r_eff;
        let p_cool = (self.temp_c - ambient_c) / self.config.thermal_resistance_k_per_w;
        self.temp_c += ((p_loss - p_cool) / self.config.thermal_capacitance_j_per_k) * dt_s;
        Ok(thrust_cmd * self.derate_factor())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_non_finite_and_negative_dt() {
        let mut m = MotorThermalModel::new(ThermalConfig::default(), 25.0).unwrap();
        assert_eq!(
            m.step(f64::NAN, 25.0, 0.1, 1.0),
            Err(ThermalError::NonFiniteInput)
        );
        assert_eq!(
            m.step(10.0, f64::INFINITY, 0.1, 1.0),
            Err(ThermalError::NonFiniteInput)
        );
        assert_eq!(
            m.step(10.0, 25.0, -0.01, 1.0),
            Err(ThermalError::InvalidParameter("dt_s_must_be_non_negative"))
        );
        assert!(MotorThermalModel::new(ThermalConfig::default(), f64::NAN).is_err());
    }

    #[test]
    fn heats_up_and_derates_smoothly() {
        let cfg = ThermalConfig::default();
        let mut m = MotorThermalModel::new(cfg, 25.0).unwrap();
        assert!((m.derate_factor() - 1.0).abs() < 1e-12);
        for _ in 0..400 {
            let _ = m.step(35.0, 25.0, 0.5, 1.0).unwrap();
        }
        assert!(m.temp_c() > cfg.t_derate_start_c);
        let limited = m.step(35.0, 25.0, 0.5, 0.8).unwrap();
        assert!(limited < 0.8 && limited >= 0.8 * cfg.min_derate_factor);
    }

    #[test]
    fn clamps_at_min_derate_above_full_temp() {
        let cfg = ThermalConfig::default();
        let m = MotorThermalModel::new(cfg, 140.0).unwrap();
        assert!((m.derate_factor() - cfg.min_derate_factor).abs() < 1e-12);
    }
}
