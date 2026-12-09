//! Pitot-tube icing/blockage detector and GPS-wind synthetic airspeed failsafe.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PitotStatus {
    Healthy,
    SuspectedIcing,
    BlockedFallback,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitotFailsafeConfig {
    pub residual_threshold_mps: f64,
    pub trigger_count: usize,
    pub recovery_count: usize,
    pub min_airspeed_mps: f64,
}

impl Default for PitotFailsafeConfig {
    fn default() -> Self {
        Self {
            residual_threshold_mps: 4.0,
            trigger_count: 3,
            recovery_count: 5,
            min_airspeed_mps: 5.0,
        }
    }
}

impl PitotFailsafeConfig {
    pub fn validate(&self) -> Result<(), &'static str> {
        if !self.residual_threshold_mps.is_finite() || self.residual_threshold_mps <= 0.0 {
            return Err("residual_threshold_mps must be finite and positive");
        }
        if !self.min_airspeed_mps.is_finite() || self.min_airspeed_mps < 0.0 {
            return Err("min_airspeed_mps must be finite and non-negative");
        }
        if self.trigger_count == 0 || self.recovery_count == 0 {
            return Err("trigger_count and recovery_count must be positive");
        }
        Ok(())
    }
}
