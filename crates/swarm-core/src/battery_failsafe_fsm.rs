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
        Ok(Self { config, stage: BatteryStage::Normal, sag_timer_sec: 0.0 })
    }

    pub fn stage(&self) -> BatteryStage { self.stage }
    pub fn sag_timer_sec(&self) -> f64 { self.sag_timer_sec }

    pub fn classify(&self, voltage_v: f64) -> BatteryStage {
        if voltage_v <= self.config.emergency_cutoff_v { BatteryStage::EmergencyCutoff }
        else if voltage_v <= self.config.critical_land_v { BatteryStage::CriticalLand }
        else if voltage_v <= self.config.low_rtl_v { BatteryStage::LowRtl }
        else if voltage_v <= self.config.warn_v { BatteryStage::Warn }
        else { BatteryStage::Normal }
    }

    pub fn update(&mut self, voltage_v: f64, dt_sec: f64) -> Result<BatteryStage, BatteryFailsafeError> {
        if !voltage_v.is_finite() || !dt_sec.is_finite() {
            return Err(BatteryFailsafeError::NonFiniteInput);
        }
        if dt_sec < 0.0 {
            return Err(BatteryFailsafeError::NegativeDwellTime);
        }
        let instantaneous = self.classify(voltage_v);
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
