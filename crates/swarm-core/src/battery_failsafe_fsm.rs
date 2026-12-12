//! Multi-stage latched battery failsafe FSM with voltage-sag persistence.

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum BatteryStage {
    Normal = 0,
    Warn = 1,
    LowRtl = 2,
    CriticalLand = 3,
    EmergencyCutoff = 4,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BatteryFailsafeError {
    NonFiniteInput,
    NonPositiveVoltage,
    NonMonotonicThresholds,
    NegativeDwellTime,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryFailsafeConfig {
    pub warn_v: f64,
    pub low_rtl_v: f64,
    pub critical_land_v: f64,
    pub emergency_cutoff_v: f64,
    pub sag_persistence_sec: f64,
}

impl BatteryFailsafeConfig {
    pub fn validate(&self) -> Result<(), BatteryFailsafeError> {
        let vals = [
            self.warn_v,
            self.low_rtl_v,
            self.critical_land_v,
            self.emergency_cutoff_v,
            self.sag_persistence_sec,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(BatteryFailsafeError::NonFiniteInput);
        }
        if self.sag_persistence_sec < 0.0 {
            return Err(BatteryFailsafeError::NegativeDwellTime);
        }
        if self.emergency_cutoff_v <= 0.0 {
            return Err(BatteryFailsafeError::NonPositiveVoltage);
        }
        if !(self.warn_v > self.low_rtl_v
            && self.low_rtl_v > self.critical_land_v
            && self.critical_land_v > self.emergency_cutoff_v)
        {
            return Err(BatteryFailsafeError::NonMonotonicThresholds);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct BatteryFailsafeFsm {
    config: BatteryFailsafeConfig,
    stage: BatteryStage,
    sag_timer_sec: f64,
}

impl BatteryFailsafeFsm {
    pub fn new(config: BatteryFailsafeConfig) -> Result<Self, BatteryFailsafeError> {
        config.validate()?;
        Ok(Self {
            config,
            stage: BatteryStage::Normal,
            sag_timer_sec: 0.0,
        })
    }

    pub fn stage(&self) -> BatteryStage {
        self.stage
    }
    pub fn sag_timer_sec(&self) -> f64 {
        self.sag_timer_sec
    }

    pub fn classify(&self, voltage_v: f64) -> Result<BatteryStage, BatteryFailsafeError> {
        if !voltage_v.is_finite() {
            return Err(BatteryFailsafeError::NonFiniteInput);
        }
        if voltage_v <= self.config.emergency_cutoff_v {
            Ok(BatteryStage::EmergencyCutoff)
        } else if voltage_v <= self.config.critical_land_v {
            Ok(BatteryStage::CriticalLand)
        } else if voltage_v <= self.config.low_rtl_v {
            Ok(BatteryStage::LowRtl)
        } else if voltage_v <= self.config.warn_v {
            Ok(BatteryStage::Warn)
        } else {
            Ok(BatteryStage::Normal)
        }
    }

    pub fn update(
        &mut self,
        voltage_v: f64,
        dt_sec: f64,
    ) -> Result<BatteryStage, BatteryFailsafeError> {
        if !voltage_v.is_finite() || !dt_sec.is_finite() {
            return Err(BatteryFailsafeError::NonFiniteInput);
        }
        if dt_sec < 0.0 {
            return Err(BatteryFailsafeError::NegativeDwellTime);
        }
        let instantaneous = self.classify(voltage_v)?;
        if instantaneous > self.stage {
            self.sag_timer_sec += dt_sec;
            if self.sag_timer_sec >= self.config.sag_persistence_sec {
                self.stage = instantaneous;
                self.sag_timer_sec = 0.0;
            }
        } else {
            self.sag_timer_sec = 0.0;
        }
        Ok(self.stage)
    }

    pub fn reset(&mut self) {
        self.stage = BatteryStage::Normal;
        self.sag_timer_sec = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> BatteryFailsafeConfig {
        BatteryFailsafeConfig {
            warn_v: 14.8,
            low_rtl_v: 14.0,
            critical_land_v: 13.2,
            emergency_cutoff_v: 12.4,
            sag_persistence_sec: 1.5,
        }
    }

    #[test]
    fn rejects_invalid_configs_and_inputs() {
        let mut bad = cfg();
        bad.warn_v = f64::NAN;
        assert_eq!(
            BatteryFailsafeFsm::new(bad),
            Err(BatteryFailsafeError::NonFiniteInput)
        );
        let mut non_mono = cfg();
        non_mono.low_rtl_v = 15.0;
        assert_eq!(
            BatteryFailsafeFsm::new(non_mono),
            Err(BatteryFailsafeError::NonMonotonicThresholds)
        );
        let mut neg_dwell = cfg();
        neg_dwell.sag_persistence_sec = -0.1;
        assert_eq!(
            BatteryFailsafeFsm::new(neg_dwell),
            Err(BatteryFailsafeError::NegativeDwellTime)
        );
        let mut fsm = BatteryFailsafeFsm::new(cfg()).unwrap();
        assert_eq!(
            fsm.update(f64::INFINITY, 0.5),
            Err(BatteryFailsafeError::NonFiniteInput)
        );
        assert_eq!(
            fsm.update(15.0, -0.5),
            Err(BatteryFailsafeError::NegativeDwellTime)
        );
    }

    #[test]
    fn transient_sag_resets_timer_without_latching() {
        let mut fsm = BatteryFailsafeFsm::new(cfg()).unwrap();
        assert_eq!(fsm.update(14.5, 1.0).unwrap(), BatteryStage::Normal);
        assert_eq!(fsm.update(15.2, 0.5).unwrap(), BatteryStage::Normal);
        assert_eq!(fsm.sag_timer_sec(), 0.0);
    }

    #[test]
    fn persistent_sag_latches_monotonically_until_reset() {
        let mut fsm = BatteryFailsafeFsm::new(cfg()).unwrap();
        assert_eq!(fsm.update(13.8, 1.0).unwrap(), BatteryStage::Normal);
        assert_eq!(fsm.update(13.8, 0.5).unwrap(), BatteryStage::LowRtl);
        assert_eq!(fsm.update(16.0, 1.0).unwrap(), BatteryStage::LowRtl);
        assert_eq!(
            fsm.update(12.0, 1.5).unwrap(),
            BatteryStage::EmergencyCutoff
        );
        fsm.reset();
        assert_eq!(fsm.stage(), BatteryStage::Normal);
    }

    #[test]
    fn classify_rejects_non_finite_voltage() {
        let fsm = BatteryFailsafeFsm::new(cfg()).unwrap();
        assert_eq!(
            fsm.classify(f64::NAN),
            Err(BatteryFailsafeError::NonFiniteInput)
        );
        assert_eq!(fsm.classify(15.0), Ok(BatteryStage::Normal));
        assert_eq!(fsm.classify(12.0), Ok(BatteryStage::EmergencyCutoff));
    }
}
