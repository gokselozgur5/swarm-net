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
