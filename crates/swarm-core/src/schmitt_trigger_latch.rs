//! Dual-threshold hysteretic Schmitt trigger with rise/fall debounce dwell timers.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TriggerEdge {
    None,
    Rising,
    Falling,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SchmittConfig {
    pub low_threshold: f64,
    pub high_threshold: f64,
    pub rise_dwell_s: f64,
    pub fall_dwell_s: f64,
}

impl SchmittConfig {
    /// Creates a validated Schmitt trigger configuration.
    pub fn new(
        low_threshold: f64,
        high_threshold: f64,
        rise_dwell_s: f64,
        fall_dwell_s: f64,
    ) -> Result<Self, &'static str> {
        if !low_threshold.is_finite() || !high_threshold.is_finite() {
            return Err("thresholds must be finite");
        }
        if low_threshold >= high_threshold {
            return Err("low_threshold must be strictly less than high_threshold");
        }
        if !rise_dwell_s.is_finite() || !fall_dwell_s.is_finite() {
            return Err("dwell times must be finite");
        }
        if rise_dwell_s < 0.0 || fall_dwell_s < 0.0 {
            return Err("dwell times must be non-negative");
        }
        Ok(Self {
            low_threshold,
            high_threshold,
            rise_dwell_s,
            fall_dwell_s,
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct SchmittTriggerLatch {
    config: SchmittConfig,
    state: bool,
    dwell_elapsed_s: f64,
}

impl SchmittTriggerLatch {
    /// Creates a new Schmitt trigger latch with the given initial state.
    pub fn new(config: SchmittConfig, initial_state: bool) -> Self {
        Self {
            config,
            state: initial_state,
            dwell_elapsed_s: 0.0,
        }
    }

    /// Returns the current latched boolean state.
    pub fn state(&self) -> bool {
        self.state
    }

    /// Resets the latched state and clears any pending dwell timer.
    pub fn reset(&mut self, state: bool) {
        self.state = state;
        self.dwell_elapsed_s = 0.0;
    }

    /// Updates the trigger with a new sample and time delta, returning any edge event.
    pub fn update(&mut self, value: f64, dt_s: f64) -> Result<TriggerEdge, &'static str> {
        if !value.is_finite() || !dt_s.is_finite() || dt_s < 0.0 {
            return Err("value and dt_s must be finite, and dt_s must be non-negative");
        }
        if !self.state {
            if value >= self.config.high_threshold {
                self.dwell_elapsed_s += dt_s;
                if self.dwell_elapsed_s >= self.config.rise_dwell_s {
                    self.state = true;
                    self.dwell_elapsed_s = 0.0;
                    return Ok(TriggerEdge::Rising);
                }
            } else {
                self.dwell_elapsed_s = 0.0;
            }
        } else if value <= self.config.low_threshold {
            self.dwell_elapsed_s += dt_s;
            if self.dwell_elapsed_s >= self.config.fall_dwell_s {
                self.state = false;
                self.dwell_elapsed_s = 0.0;
                return Ok(TriggerEdge::Falling);
            }
        } else {
            self.dwell_elapsed_s = 0.0;
        }
        Ok(TriggerEdge::None)
    }
}
