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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GnssCn0Report {
    pub baseline_cn0_db_hz: f64,
    pub baseline_agc_db: f64,
    pub cn0_drop_db: f64,
    pub agc_drop_db: f64,
    pub severity: JamSeverity,
}

#[derive(Debug, Clone)]
pub struct GnssCn0JamDetector {
    config: GnssCn0Config,
    cn0_window: VecDeque<f64>,
    agc_window: VecDeque<f64>,
}

impl GnssCn0JamDetector {
    pub fn new(config: GnssCn0Config) -> Result<Self, &'static str> {
        config.validate()?;
        Ok(Self {
            config,
            cn0_window: VecDeque::with_capacity(config.window_size),
            agc_window: VecDeque::with_capacity(config.window_size),
        })
    }

    pub fn evaluate(&mut self, sats_cn0: &[f64], agc_db: f64) -> Result<GnssCn0Report, &'static str> {
        if sats_cn0.is_empty() || !agc_db.is_finite() || sats_cn0.iter().any(|v| !v.is_finite()) {
            return Err("invalid satellite C/N0 or AGC reading");
        }
        let mean_cn0 = sats_cn0.iter().sum::<f64>() / sats_cn0.len() as f64;
        let base_cn0 = if self.cn0_window.is_empty() {
            mean_cn0
        } else {
            self.cn0_window.iter().sum::<f64>() / self.cn0_window.len() as f64
        };
        let base_agc = if self.agc_window.is_empty() {
            agc_db
        } else {
            self.agc_window.iter().sum::<f64>() / self.agc_window.len() as f64
        };
        let cn0_drop = (base_cn0 - mean_cn0).max(0.0);
        let agc_drop = (base_agc - agc_db).max(0.0);
        let severity = self.classify(cn0_drop, agc_drop, sats_cn0.len());
        if severity == JamSeverity::Clear || self.cn0_window.is_empty() {
            if self.cn0_window.len() == self.config.window_size {
                self.cn0_window.pop_front();
                self.agc_window.pop_front();
            }
            self.cn0_window.push_back(mean_cn0);
            self.agc_window.push_back(agc_db);
        }
        Ok(GnssCn0Report {
            baseline_cn0_db_hz: base_cn0,
            baseline_agc_db: base_agc,
            cn0_drop_db: cn0_drop,
            agc_drop_db: agc_drop,
            severity,
        })
    }

    fn classify(&self, cn0_drop: f64, agc_drop: f64, sat_count: usize) -> JamSeverity {
        if cn0_drop >= self.config.cn0_drop_crit_db && agc_drop >= self.config.agc_drop_warn_db {
            JamSeverity::Critical
        } else if cn0_drop >= self.config.cn0_drop_warn_db && agc_drop >= self.config.agc_drop_warn_db {
            JamSeverity::Jammed
        } else if cn0_drop >= self.config.cn0_drop_warn_db || sat_count < self.config.min_sats {
            JamSeverity::Suspect
        } else {
            JamSeverity::Clear
        }
    }
}
