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

    /// Return the currently active relay index, if any.
    pub fn active_relay(&self) -> Option<usize> {
        self.active_relay
    }

    /// Reset active and pending handover state.
    pub fn reset(&mut self) {
        self.active_relay = None;
        self.pending_relay = None;
        self.pending_elapsed_s = 0.0;
    }

    /// Evaluate relay RSSI measurements over `dt_s` seconds and return a handover decision.
    pub fn update(
        &mut self,
        rssi_dbm: &[f64],
        dt_s: f64,
    ) -> Result<HandoverDecision, &'static str> {
        if !dt_s.is_finite() || dt_s < 0.0 {
            return Err("dt_s must be finite and non-negative");
        }
        let best = rssi_dbm
            .iter()
            .enumerate()
            .filter(|(_, &r)| r.is_finite() && r >= self.config.min_rssi_dbm)
            .max_by(|(_, a), (_, b)| a.total_cmp(b))
            .map(|(i, &r)| (i, r));

        let Some((best_idx, best_rssi)) = best else {
            self.reset();
            return Ok(self.decision(false));
        };

        let Some(curr_idx) = self.active_relay else {
            self.active_relay = Some(best_idx);
            return Ok(self.decision(true));
        };

        let curr_rssi = rssi_dbm.get(curr_idx).copied().filter(|r| r.is_finite());
        let trigger = match curr_rssi {
            Some(c) if c >= self.config.min_rssi_dbm => {
                best_idx != curr_idx && best_rssi > c + self.config.hysteresis_db
            }
            _ => true,
        };

        if !trigger {
            self.pending_relay = None;
            self.pending_elapsed_s = 0.0;
            return Ok(self.decision(false));
        }

        if self.pending_relay == Some(best_idx) {
            self.pending_elapsed_s += dt_s;
        } else {
            self.pending_relay = Some(best_idx);
            self.pending_elapsed_s = dt_s;
        }

        if self.pending_elapsed_s >= self.config.ttt_s {
            self.active_relay = Some(best_idx);
            self.pending_relay = None;
            self.pending_elapsed_s = 0.0;
            return Ok(self.decision(true));
        }

        Ok(self.decision(false))
    }

    fn decision(&self, switched: bool) -> HandoverDecision {
        HandoverDecision {
            active_relay: self.active_relay,
            switched,
            pending_relay: self.pending_relay,
            pending_elapsed_s: self.pending_elapsed_s,
        }
    }
}
