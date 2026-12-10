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
