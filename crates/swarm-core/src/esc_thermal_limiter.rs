//! ESC MOSFET junction temperature estimator and current-throttle limiter.

/// Configuration for the ESC MOSFET thermal model and current limiter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EscThermalConfig {
    pub r_ds_on_ohm: f64,
    pub r_th_ja_c_per_w: f64,
    pub c_th_j_per_c: f64,
    pub t_derate_start_c: f64,
    pub t_cutoff_c: f64,
    pub t_recover_c: f64,
    pub max_current_a: f64,
}

/// Errors returned when validating ESC thermal configuration or inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EscThermalError {
    InvalidParameter,
    InvalidThresholdOrder,
}

/// Estimates MOSFET junction temperature and computes current throttle limits.
#[derive(Debug, Clone, PartialEq)]
pub struct EscThermalLimiter {
    config: EscThermalConfig,
    junction_temp_c: f64,
    cutoff_active: bool,
}

impl EscThermalLimiter {
    /// Creates a new limiter after validating finite positive parameters and thresholds.
    pub fn new(config: EscThermalConfig, ambient_temp_c: f64) -> Result<Self, EscThermalError> {
        let params = [
            config.r_ds_on_ohm,
            config.r_th_ja_c_per_w,
            config.c_th_j_per_c,
            config.max_current_a,
        ];
        if params.iter().any(|v| !v.is_finite() || *v <= 0.0) || !ambient_temp_c.is_finite() {
            return Err(EscThermalError::InvalidParameter);
        }
        if !config.t_derate_start_c.is_finite()
            || !config.t_cutoff_c.is_finite()
            || !config.t_recover_c.is_finite()
            || config.t_recover_c >= config.t_cutoff_c
            || config.t_derate_start_c >= config.t_cutoff_c
        {
            return Err(EscThermalError::InvalidThresholdOrder);
        }
        Ok(Self {
            config,
            junction_temp_c: ambient_temp_c,
            cutoff_active: ambient_temp_c >= config.t_cutoff_c,
        })
    }

    /// Advances the thermal model by `dt_s` and returns the allowed phase current.
    pub fn step(
        &mut self,
        phase_current_a: f64,
        ambient_temp_c: f64,
        dt_s: f64,
    ) -> Result<f64, EscThermalError> {
        if !phase_current_a.is_finite()
            || !ambient_temp_c.is_finite()
            || !dt_s.is_finite()
            || dt_s <= 0.0
        {
            return Err(EscThermalError::InvalidParameter);
        }
        let p_loss = phase_current_a * phase_current_a * self.config.r_ds_on_ohm;
        let p_diss = (self.junction_temp_c - ambient_temp_c) / self.config.r_th_ja_c_per_w;
        self.junction_temp_c += ((p_loss - p_diss) / self.config.c_th_j_per_c) * dt_s;
        if self.junction_temp_c >= self.config.t_cutoff_c {
            self.cutoff_active = true;
        } else if self.cutoff_active && self.junction_temp_c <= self.config.t_recover_c {
            self.cutoff_active = false;
        }
        Ok(self.current_limit_a())
    }

    /// Returns the current limit in amperes based on junction temperature and cutoff state.
    pub fn current_limit_a(&self) -> f64 {
        if self.cutoff_active {
            return 0.0;
        }
        if self.junction_temp_c <= self.config.t_derate_start_c {
            return self.config.max_current_a;
        }
        let span = self.config.t_cutoff_c - self.config.t_derate_start_c;
        let ratio = ((self.config.t_cutoff_c - self.junction_temp_c) / span).clamp(0.0, 1.0);
        self.config.max_current_a * ratio
    }

    /// Returns the estimated MOSFET junction temperature in Celsius.
    pub fn junction_temp_c(&self) -> f64 {
        self.junction_temp_c
    }

    /// Returns true if hysteretic thermal cutoff is currently latched.
    pub fn is_cutoff_active(&self) -> bool {
        self.cutoff_active
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> EscThermalConfig {
        EscThermalConfig {
            r_ds_on_ohm: 0.005,
            r_th_ja_c_per_w: 2.0,
            c_th_j_per_c: 5.0,
            t_derate_start_c: 90.0,
            t_cutoff_c: 120.0,
            t_recover_c: 100.0,
            max_current_a: 60.0,
        }
    }

    #[test]
    fn rejects_invalid_params_and_thresholds() {
        let mut cfg = default_cfg();
        cfg.r_th_ja_c_per_w = 0.0;
        assert_eq!(
            EscThermalLimiter::new(cfg, 25.0),
            Err(EscThermalError::InvalidParameter)
        );
        cfg.r_th_ja_c_per_w = f64::NAN;
        assert_eq!(
            EscThermalLimiter::new(cfg, 25.0),
            Err(EscThermalError::InvalidParameter)
        );
        let mut bad_ord = default_cfg();
        bad_ord.t_recover_c = 125.0;
        assert_eq!(
            EscThermalLimiter::new(bad_ord, 25.0),
            Err(EscThermalError::InvalidThresholdOrder)
        );
    }

    #[test]
    fn linear_derating_and_hysteretic_cutoff_recovery() {
        let mut lim = EscThermalLimiter::new(default_cfg(), 25.0).unwrap();
        let limit = lim.step(50.0, 25.0, 1.0).unwrap();
        assert_eq!(limit, 60.0);
        for _ in 0..40 {
            lim.step(100.0, 25.0, 1.0).unwrap();
        }
        assert!(lim.is_cutoff_active());
        assert_eq!(lim.current_limit_a(), 0.0);
        while lim.is_cutoff_active() {
            lim.step(0.0, 25.0, 1.0).unwrap();
        }
        assert!(lim.junction_temp_c() <= 100.0);
        assert!(lim.current_limit_a() > 0.0);
    }

    #[test]
    fn rejects_invalid_step_inputs() {
        let mut lim = EscThermalLimiter::new(default_cfg(), 25.0).unwrap();
        assert_eq!(
            lim.step(10.0, 25.0, 0.0),
            Err(EscThermalError::InvalidParameter)
        );
        assert_eq!(
            lim.step(f64::INFINITY, 25.0, 1.0),
            Err(EscThermalError::InvalidParameter)
        );
    }
}
