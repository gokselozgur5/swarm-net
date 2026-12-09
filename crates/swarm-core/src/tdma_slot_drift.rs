//! TDMA guard-band clock-drift margin calculator and adjacent-slot collision detector.

/// Configuration for TDMA slot timing and clock drift bounds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TdmaSlotDriftConfig {
    pub slot_duration_ms: f64,
    pub guard_band_ms: f64,
    pub max_drift_ppm: f64,
    pub sync_interval_s: f64,
}

/// Evaluation result for TDMA guard-band margin and slot collision risk.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TdmaSlotDriftReport {
    pub worst_case_drift_ms: f64,
    pub remaining_margin_ms: f64,
    pub collides: bool,
}

impl TdmaSlotDriftConfig {
    /// Validate that all timing parameters are finite and strictly positive.
    pub fn validate(&self) -> Result<(), &'static str> {
        let vals = [
            self.slot_duration_ms,
            self.guard_band_ms,
            self.max_drift_ppm,
            self.sync_interval_s,
        ];
        if vals.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err("all TDMA timing parameters must be finite and positive");
        }
        Ok(())
    }
}
