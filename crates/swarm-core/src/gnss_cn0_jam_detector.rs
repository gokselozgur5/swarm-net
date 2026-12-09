use std::collections::VecDeque;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JamSeverity {
    Clear,
    Suspect,
    Jammed,
    Critical,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GnssCn0Config {
    pub window_size: usize,
    pub cn0_drop_warn_db: f64,
    pub cn0_drop_crit_db: f64,
    pub agc_drop_warn_db: f64,
    pub min_sats: usize,
}

impl Default for GnssCn0Config {
    fn default() -> Self {
        Self {
            window_size: 16,
            cn0_drop_warn_db: 6.0,
            cn0_drop_crit_db: 12.0,
            agc_drop_warn_db: 4.0,
            min_sats: 4,
        }
    }
}

impl GnssCn0Config {
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.window_size == 0 || self.min_sats == 0 {
            return Err("window_size and min_sats must be positive");
        }
        if !self.cn0_drop_warn_db.is_finite()
            || !self.cn0_drop_crit_db.is_finite()
            || !self.agc_drop_warn_db.is_finite()
            || self.cn0_drop_warn_db <= 0.0
            || self.cn0_drop_crit_db < self.cn0_drop_warn_db
            || self.agc_drop_warn_db <= 0.0
        {
            return Err("invalid threshold configuration");
        }
        Ok(())
    }
}
