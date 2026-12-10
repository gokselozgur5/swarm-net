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
