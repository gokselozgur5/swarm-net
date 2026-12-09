//! Trapezoidal Coulomb counter SoC estimator with OCV rest recalibration.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoulombCounterConfig {
    pub capacity_ah: f64,
    pub peukert_exp: f64,
    pub coulombic_eff: f64,
    pub rest_current_a: f64,
    pub ocv_blend_alpha: f64,
}

impl Default for CoulombCounterConfig {
    fn default() -> Self {
        Self {
            capacity_ah: 10.0,
            peukert_exp: 1.05,
            coulombic_eff: 0.98,
            rest_current_a: 0.1,
            ocv_blend_alpha: 0.15,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct CoulombCounter {
    pub(crate) config: CoulombCounterConfig,
    pub(crate) soc: f64,
    pub(crate) prev_current_a: Option<f64>,
}

impl CoulombCounter {
    pub fn new(config: CoulombCounterConfig, initial_soc: f64) -> Result<Self, &'static str> {
        if !config.capacity_ah.is_finite() || config.capacity_ah <= 0.0 {
            return Err("capacity_ah must be finite and positive");
        }
        if !config.peukert_exp.is_finite() || config.peukert_exp < 1.0 {
            return Err("peukert_exp must be finite and >= 1.0");
        }
        if !config.coulombic_eff.is_finite() || config.coulombic_eff <= 0.0 || config.coulombic_eff > 1.0 {
            return Err("coulombic_eff must be in (0, 1]");
        }
        if !initial_soc.is_finite() {
            return Err("initial_soc must be finite");
        }
        Ok(Self { config, soc: initial_soc.clamp(0.0, 1.0), prev_current_a: None })
    }

    pub fn soc(&self) -> f64 {
        self.soc
    }
}
