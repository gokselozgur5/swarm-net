//! Thermal monitoring and throttling primitives for onboard compute nodes.

/// Errors returned by thermal configuration or sample validation.
#[derive(Debug, Clone, PartialEq)]
pub enum ThermalError {
    /// Threshold ordering, hysteresis, `warning_throttle`, or `critical_throttle` is invalid.
    InvalidThresholds,
    /// Temperature reading is NaN or infinite.
    NonFiniteTemperature,
}

/// Discrete thermal severity level.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ThermalLevel {
    Normal,
    Warning,
    Critical,
    Shutdown,
}

/// Thresholds and throttling policy for a thermal monitor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalConfig {
    pub warning_c: f32,
    pub critical_c: f32,
    pub shutdown_c: f32,
    pub hysteresis_c: f32,
    pub warning_throttle: f32,
    pub critical_throttle: f32,
}

impl Default for ThermalConfig {
    fn default() -> Self {
        Self {
            warning_c: 70.0,
            critical_c: 85.0,
            shutdown_c: 95.0,
            hysteresis_c: 3.0,
            warning_throttle: 0.75,
            critical_throttle: 0.35,
        }
    }
}

/// Stateful thermal monitor with hysteresis-backed level transitions.
#[derive(Debug, Clone)]
pub struct ThermalMonitor {
    config: ThermalConfig,
    level: ThermalLevel,
    last_temp_c: Option<f32>,
    max_temp_c: Option<f32>,
}

impl ThermalMonitor {
    /// Creates a new monitor after validating threshold ordering.
    ///
    /// `warning_throttle` and `critical_throttle` must each be finite and in `[0.0, 1.0]`.
    pub fn new(config: ThermalConfig) -> Result<Self, ThermalError> {
        if !config.warning_c.is_finite()
            || !config.critical_c.is_finite()
            || !config.shutdown_c.is_finite()
            || !config.hysteresis_c.is_finite()
            || config.hysteresis_c < 0.0
            || !(config.warning_c < config.critical_c && config.critical_c < config.shutdown_c)
            || !config.warning_throttle.is_finite()
            || !config.critical_throttle.is_finite()
            || !(0.0..=1.0).contains(&config.warning_throttle)
            || !(0.0..=1.0).contains(&config.critical_throttle)
        {
            return Err(ThermalError::InvalidThresholds);
        }
        Ok(Self {
            config,
            level: ThermalLevel::Normal,
            last_temp_c: None,
            max_temp_c: None,
        })
    }

    /// Updates the monitor with a new temperature reading in Celsius.
    pub fn update(&mut self, temp_c: f32) -> Result<ThermalLevel, ThermalError> {
        if !temp_c.is_finite() {
            return Err(ThermalError::NonFiniteTemperature);
        }
        self.last_temp_c = Some(temp_c);
        self.max_temp_c = Some(self.max_temp_c.map_or(temp_c, |m| m.max(temp_c)));
        self.level = self.next_level(temp_c);
        Ok(self.level)
    }

    fn next_level(&self, temp_c: f32) -> ThermalLevel {
        let h = self.config.hysteresis_c;
        if temp_c >= self.config.shutdown_c
            || (self.level == ThermalLevel::Shutdown && temp_c >= self.config.shutdown_c - h)
        {
            ThermalLevel::Shutdown
        } else if temp_c >= self.config.critical_c
            || (self.level == ThermalLevel::Critical && temp_c >= self.config.critical_c - h)
        {
            ThermalLevel::Critical
        } else if temp_c >= self.config.warning_c
            || (self.level == ThermalLevel::Warning && temp_c >= self.config.warning_c - h)
        {
            ThermalLevel::Warning
        } else {
            ThermalLevel::Normal
        }
    }
}

impl ThermalMonitor {
    /// Returns the current thermal severity level.
    pub fn level(&self) -> ThermalLevel {
        self.level
    }

    /// Returns the compute throttle factor in `[0.0, 1.0]` for the current level.
    pub fn throttle_factor(&self) -> f32 {
        match self.level {
            ThermalLevel::Normal => 1.0,
            ThermalLevel::Warning => self.config.warning_throttle,
            ThermalLevel::Critical => self.config.critical_throttle,
            ThermalLevel::Shutdown => 0.0,
        }
    }

    /// Returns the most recent temperature reading in Celsius.
    pub fn last_temp_c(&self) -> Option<f32> {
        self.last_temp_c
    }

    /// Returns the peak temperature observed since creation or last reset.
    pub fn max_temp_c(&self) -> Option<f32> {
        self.max_temp_c
    }

    /// Resets the monitor state back to normal.
    pub fn reset(&mut self) {
        self.level = ThermalLevel::Normal;
        self.last_temp_c = None;
        self.max_temp_c = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_thresholds() {
        let mut cfg = ThermalConfig::default();
        cfg.critical_c = cfg.warning_c;
        assert_eq!(
            ThermalMonitor::new(cfg).unwrap_err(),
            ThermalError::InvalidThresholds
        );

        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -0.01, 1.01] {
            let mut warn = ThermalConfig::default();
            warn.warning_throttle = bad;
            assert_eq!(
                ThermalMonitor::new(warn).unwrap_err(),
                ThermalError::InvalidThresholds
            );
            let mut crit = ThermalConfig::default();
            crit.critical_throttle = bad;
            assert_eq!(
                ThermalMonitor::new(crit).unwrap_err(),
                ThermalError::InvalidThresholds
            );
        }

        for edge in [0.0_f32, 1.0] {
            let mut warn = ThermalConfig::default();
            warn.warning_throttle = edge;
            let mut mon = ThermalMonitor::new(warn).unwrap();
            assert_eq!(mon.update(72.0).unwrap(), ThermalLevel::Warning);
            assert_eq!(mon.throttle_factor(), edge);

            let mut crit = ThermalConfig::default();
            crit.critical_throttle = edge;
            let mut mon = ThermalMonitor::new(crit).unwrap();
            assert_eq!(mon.update(86.0).unwrap(), ThermalLevel::Critical);
            assert_eq!(mon.throttle_factor(), edge);
        }
    }

    #[test]
    fn transitions_with_hysteresis_and_throttle() {
        let mut mon = ThermalMonitor::new(ThermalConfig::default()).unwrap();
        assert_eq!(mon.update(65.0).unwrap(), ThermalLevel::Normal);
        assert_eq!(mon.throttle_factor(), 1.0);
        assert_eq!(mon.update(72.0).unwrap(), ThermalLevel::Warning);
        assert_eq!(mon.throttle_factor(), 0.75);
        assert_eq!(mon.update(68.0).unwrap(), ThermalLevel::Warning);
        assert_eq!(mon.update(66.5).unwrap(), ThermalLevel::Normal);
        assert_eq!(mon.update(86.0).unwrap(), ThermalLevel::Critical);
        assert_eq!(mon.throttle_factor(), 0.35);
        assert_eq!(mon.update(96.0).unwrap(), ThermalLevel::Shutdown);
        assert_eq!(mon.throttle_factor(), 0.0);
        assert_eq!(mon.max_temp_c(), Some(96.0));
    }

    #[test]
    fn cooling_directly_into_a_lower_recovery_band_preserves_its_alarm() {
        for (hot, cooler, expected) in [
            (96.0, 84.0, ThermalLevel::Critical),
            (86.0, 68.0, ThermalLevel::Warning),
            (96.0, 68.0, ThermalLevel::Warning),
        ] {
            let mut monitor = ThermalMonitor::new(ThermalConfig::default()).unwrap();
            monitor.update(hot).unwrap();
            assert_eq!(monitor.update(cooler), Ok(expected));
            assert_eq!(monitor.update(66.0), Ok(ThermalLevel::Normal));
        }
    }

    #[test]
    fn holds_shutdown_inside_recovery_band() {
        let mut mon = ThermalMonitor::new(ThermalConfig::default()).unwrap();
        assert_eq!(mon.update(96.0).unwrap(), ThermalLevel::Shutdown);
        assert_eq!(mon.throttle_factor(), 0.0);
        assert_eq!(mon.update(94.5).unwrap(), ThermalLevel::Shutdown);
        assert_eq!(mon.throttle_factor(), 0.0);
        assert_eq!(mon.update(91.0).unwrap(), ThermalLevel::Critical);
        assert_eq!(mon.throttle_factor(), 0.35);
    }

    #[test]
    fn holds_critical_inside_recovery_band() {
        let mut mon = ThermalMonitor::new(ThermalConfig::default()).unwrap();
        assert_eq!(mon.update(86.0).unwrap(), ThermalLevel::Critical);
        assert_eq!(mon.throttle_factor(), 0.35);
        assert_eq!(mon.update(84.5).unwrap(), ThermalLevel::Critical);
        assert_eq!(mon.update(81.0).unwrap(), ThermalLevel::Warning);
        assert_eq!(mon.throttle_factor(), 0.75);
        assert_eq!(mon.update(96.0).unwrap(), ThermalLevel::Shutdown);
        assert_eq!(mon.throttle_factor(), 0.0);
    }

    #[test]
    fn rejects_non_finite_and_resets_cleanly() {
        let mut mon = ThermalMonitor::new(ThermalConfig::default()).unwrap();
        assert_eq!(
            mon.update(f32::NAN).unwrap_err(),
            ThermalError::NonFiniteTemperature
        );
        mon.update(80.0).unwrap();
        mon.reset();
        assert_eq!(mon.level(), ThermalLevel::Normal);
        assert_eq!(mon.last_temp_c(), None);
        assert_eq!(mon.max_temp_c(), None);
    }
}
