//! UWB first-path vs total-received-power NLOS range-bias classifier.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NlosClass {
    Los,
    Uncertain,
    Nlos,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NlosConfig {
    pub los_delta_db: f64,
    pub nlos_delta_db: f64,
    pub max_bias_m: f64,
    pub nlos_var_scale: f64,
    pub base_var_m2: f64,
}

impl Default for NlosConfig {
    fn default() -> Self {
        Self {
            los_delta_db: 6.0,
            nlos_delta_db: 12.0,
            max_bias_m: 1.5,
            nlos_var_scale: 9.0,
            base_var_m2: 0.04,
        }
    }
}

impl NlosConfig {
    pub fn validate(&self) -> Result<(), &'static str> {
        let vals = [
            self.los_delta_db,
            self.nlos_delta_db,
            self.max_bias_m,
            self.nlos_var_scale,
            self.base_var_m2,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err("config contains non-finite value");
        }
        if self.los_delta_db < 0.0 || self.nlos_delta_db <= self.los_delta_db {
            return Err("invalid delta thresholds");
        }
        if self.max_bias_m < 0.0 || self.nlos_var_scale < 1.0 || self.base_var_m2 <= 0.0 {
            return Err("invalid bias or variance parameters");
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NlosReading {
    pub raw_range_m: f64,
    pub rx_power_dbm: f64,
    pub fp_power_dbm: f64,
}

impl NlosReading {
    pub fn validate(&self) -> Result<(), &'static str> {
        if !self.raw_range_m.is_finite()
            || !self.rx_power_dbm.is_finite()
            || !self.fp_power_dbm.is_finite()
        {
            return Err("reading contains non-finite value");
        }
        if self.raw_range_m < 0.0 {
            return Err("raw_range_m must be non-negative");
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NlosEstimate {
    pub class: NlosClass,
    pub nlos_prob: f64,
    pub corrected_range_m: f64,
    pub variance_m2: f64,
}

pub fn classify_uwb_nlos(
    reading: &NlosReading,
    cfg: &NlosConfig,
) -> Result<NlosEstimate, &'static str> {
    cfg.validate()?;
    reading.validate()?;

    let delta_db = (reading.rx_power_dbm - reading.fp_power_dbm).max(0.0);
    let span = cfg.nlos_delta_db - cfg.los_delta_db;
    let nlos_prob = ((delta_db - cfg.los_delta_db) / span).clamp(0.0, 1.0);

    let class = if delta_db <= cfg.los_delta_db {
        NlosClass::Los
    } else if delta_db >= cfg.nlos_delta_db {
        NlosClass::Nlos
    } else {
        NlosClass::Uncertain
    };

    let corrected_range_m = (reading.raw_range_m - nlos_prob * cfg.max_bias_m).max(0.0);
    let variance_m2 = cfg.base_var_m2 * (1.0 + nlos_prob * (cfg.nlos_var_scale - 1.0));

    Ok(NlosEstimate {
        class,
        nlos_prob,
        corrected_range_m,
        variance_m2,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_los_uncertain_nlos_and_clamping() {
        let cfg = NlosConfig::default();
        let los = classify_uwb_nlos(
            &NlosReading {
                raw_range_m: 10.0,
                rx_power_dbm: -80.0,
                fp_power_dbm: -84.0,
            },
            &cfg,
        )
        .unwrap();
        assert_eq!(los.class, NlosClass::Los);
        assert_eq!(los.nlos_prob, 0.0);
        assert!((los.corrected_range_m - 10.0).abs() < 1e-9);
        assert!((los.variance_m2 - cfg.base_var_m2).abs() < 1e-9);

        let mid = classify_uwb_nlos(
            &NlosReading {
                raw_range_m: 10.0,
                rx_power_dbm: -75.0,
                fp_power_dbm: -84.0,
            },
            &cfg,
        )
        .unwrap();
        assert_eq!(mid.class, NlosClass::Uncertain);
        assert!((mid.nlos_prob - 0.5).abs() < 1e-9);
        assert!((mid.corrected_range_m - 9.25).abs() < 1e-9);

        let nlos = classify_uwb_nlos(
            &NlosReading {
                raw_range_m: 1.0,
                rx_power_dbm: -70.0,
                fp_power_dbm: -85.0,
            },
            &cfg,
        )
        .unwrap();
        assert_eq!(nlos.class, NlosClass::Nlos);
        assert_eq!(nlos.nlos_prob, 1.0);
        assert_eq!(nlos.corrected_range_m, 0.0);
        assert!((nlos.variance_m2 - cfg.base_var_m2 * cfg.nlos_var_scale).abs() < 1e-9);
    }

    #[test]
    fn test_invalid_inputs_and_config() {
        let cfg = NlosConfig::default();
        assert!(classify_uwb_nlos(
            &NlosReading {
                raw_range_m: f64::NAN,
                rx_power_dbm: -80.0,
                fp_power_dbm: -84.0
            },
            &cfg
        )
        .is_err());
        assert!(classify_uwb_nlos(
            &NlosReading {
                raw_range_m: -1.0,
                rx_power_dbm: -80.0,
                fp_power_dbm: -84.0
            },
            &cfg
        )
        .is_err());
        let bad_cfg = NlosConfig {
            los_delta_db: 12.0,
            nlos_delta_db: 6.0,
            ..cfg
        };
        assert!(classify_uwb_nlos(
            &NlosReading {
                raw_range_m: 5.0,
                rx_power_dbm: -80.0,
                fp_power_dbm: -84.0
            },
            &bad_cfg
        )
        .is_err());
    }
}
