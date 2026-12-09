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
        if !config.coulombic_eff.is_finite()
            || config.coulombic_eff <= 0.0
            || config.coulombic_eff > 1.0
        {
            return Err("coulombic_eff must be in (0, 1]");
        }
        if !initial_soc.is_finite() {
            return Err("initial_soc must be finite");
        }
        Ok(Self {
            config,
            soc: initial_soc.clamp(0.0, 1.0),
            prev_current_a: None,
        })
    }

    pub fn soc(&self) -> f64 {
        self.soc
    }

    pub fn step(
        &mut self,
        current_a: f64,
        dt_s: f64,
        ocv_soc: Option<f64>,
    ) -> Result<f64, &'static str> {
        if !current_a.is_finite() || !dt_s.is_finite() || dt_s <= 0.0 {
            return Err("current_a must be finite and dt_s must be finite and positive");
        }
        let avg_i = match self.prev_current_a {
            Some(prev) => 0.5 * (prev + current_a),
            None => current_a,
        };
        self.prev_current_a = Some(current_a);

        let eff_i = if avg_i >= 0.0 {
            avg_i.powf(self.config.peukert_exp)
        } else {
            avg_i * self.config.coulombic_eff
        };
        let delta_ah = eff_i * dt_s / 3600.0;
        self.soc = (self.soc - delta_ah / self.config.capacity_ah).clamp(0.0, 1.0);

        if current_a.abs() <= self.config.rest_current_a {
            if let Some(target) = ocv_soc {
                if !target.is_finite() {
                    return Err("ocv_soc must be finite");
                }
                let alpha = self.config.ocv_blend_alpha.clamp(0.0, 1.0);
                let clamped = target.clamp(0.0, 1.0);
                self.soc = ((1.0 - alpha) * self.soc + alpha * clamped).clamp(0.0, 1.0);
            }
        }
        Ok(self.soc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_inputs() {
        let mut bad = CoulombCounterConfig::default();
        bad.capacity_ah = 0.0;
        assert!(CoulombCounter::new(bad, 0.5).is_err());

        let mut cc = CoulombCounter::new(CoulombCounterConfig::default(), 0.8).unwrap();
        assert!(cc.step(f64::NAN, 1.0, None).is_err());
        assert!(cc.step(1.0, 0.0, None).is_err());
        assert!(cc.step(0.0, 1.0, Some(f64::INFINITY)).is_err());
    }

    #[test]
    fn integrates_discharge_and_charge_trapezoidally() {
        let cfg = CoulombCounterConfig {
            capacity_ah: 10.0,
            peukert_exp: 1.0,
            coulombic_eff: 0.9,
            rest_current_a: 0.1,
            ocv_blend_alpha: 0.5,
        };
        let mut cc = CoulombCounter::new(cfg, 1.0).unwrap();
        let s1 = cc.step(10.0, 1800.0, None).unwrap(); // 5 Ah -> 0.5
        assert!((s1 - 0.5).abs() < 1e-9);
        let s2 = cc.step(-10.0, 3600.0, None).unwrap(); // avg 0 A -> 0.5
        assert!((s2 - 0.5).abs() < 1e-9);
    }

    #[test]
    fn blends_ocv_only_at_rest() {
        let cfg = CoulombCounterConfig {
            ocv_blend_alpha: 0.5,
            rest_current_a: 0.2,
            ..Default::default()
        };
        let mut cc = CoulombCounter::new(cfg, 0.4).unwrap();
        let active = cc.step(1.0, 1.0, Some(0.9)).unwrap();
        assert!(active < 0.45);
        let rested = cc.step(0.0, 1.0, Some(0.9)).unwrap();
        assert!(rested > 0.6);
    }
}
