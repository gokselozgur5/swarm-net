use std::collections::VecDeque;

/// Errors returned by [`HzRateMonitor`] configuration or sampling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RateMonitorError {
    InvalidWindow,
    InvalidTimeout,
    NonFiniteTimestamp,
    BackwardTimestamp,
}

/// Frequency and inter-arrival jitter statistics for a topic.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HzRateStats {
    pub hz: f64,
    pub min_dt_s: f64,
    pub max_dt_s: f64,
    pub std_dt_s: f64,
    pub sample_count: usize,
}

/// Sliding-window topic frequency, jitter, and staleness monitor.
#[derive(Debug, Clone)]
pub struct HzRateMonitor {
    window_size: usize,
    stale_timeout_s: f64,
    last_ts_s: Option<f64>,
    deltas: VecDeque<f64>,
}

impl HzRateMonitor {
    /// Creates a new monitor with `window_size` deltas and `stale_timeout_s`.
    pub fn new(window_size: usize, stale_timeout_s: f64) -> Result<Self, RateMonitorError> {
        if window_size == 0 {
            return Err(RateMonitorError::InvalidWindow);
        }
        if !stale_timeout_s.is_finite() || stale_timeout_s <= 0.0 {
            return Err(RateMonitorError::InvalidTimeout);
        }
        Ok(Self {
            window_size,
            stale_timeout_s,
            last_ts_s: None,
            deltas: VecDeque::with_capacity(window_size),
        })
    }
}
