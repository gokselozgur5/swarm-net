//! Hysteresis and time-to-trigger (TTT) multi-relay RF link handover controller.

/// Configuration for hysteresis and time-to-trigger handover.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HandoverConfig {
    pub hysteresis_db: f64,
    pub ttt_s: f64,
    pub min_rssi_dbm: f64,
}

impl Default for HandoverConfig {
    fn default() -> Self {
        Self {
            hysteresis_db: 3.0,
            ttt_s: 1.0,
            min_rssi_dbm: -95.0,
        }
    }
}

impl HandoverConfig {
    /// Validate configuration parameters against NaN, infinity, and negative values.
    pub fn validate(&self) -> Result<(), &'static str> {
        if !self.hysteresis_db.is_finite() || self.hysteresis_db < 0.0 {
            return Err("hysteresis_db must be finite and non-negative");
        }
        if !self.ttt_s.is_finite() || self.ttt_s < 0.0 {
            return Err("ttt_s must be finite and non-negative");
        }
        if !self.min_rssi_dbm.is_finite() {
            return Err("min_rssi_dbm must be finite");
        }
        Ok(())
    }
}

/// Result of a single handover evaluation step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HandoverDecision {
    pub active_relay: Option<usize>,
    pub switched: bool,
    pub pending_relay: Option<usize>,
    pub pending_elapsed_s: f64,
}

/// Stateful multi-relay RF link handover controller.
#[derive(Debug, Clone)]
pub struct RfLinkHandover {
    config: HandoverConfig,
    active_relay: Option<usize>,
    pending_relay: Option<usize>,
    pending_elapsed_s: f64,
}

impl RfLinkHandover {
    /// Create a new handover controller with validated configuration.
    pub fn new(config: HandoverConfig) -> Result<Self, &'static str> {
        config.validate()?;
        Ok(Self {
            config,
            active_relay: None,
            pending_relay: None,
            pending_elapsed_s: 0.0,
        })
    }
}
