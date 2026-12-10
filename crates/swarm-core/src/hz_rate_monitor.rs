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

impl HzRateMonitor {
    /// Records a message arrival timestamp in seconds.
    pub fn record_sample(&mut self, ts_s: f64) -> Result<(), RateMonitorError> {
        if !ts_s.is_finite() {
            return Err(RateMonitorError::NonFiniteTimestamp);
        }
        if let Some(prev) = self.last_ts_s {
            if ts_s < prev {
                return Err(RateMonitorError::BackwardTimestamp);
            }
            if self.deltas.len() == self.window_size {
                self.deltas.pop_front();
            }
            self.deltas.push_back(ts_s - prev);
        }
        self.last_ts_s = Some(ts_s);
        Ok(())
    }

    /// Returns frequency and jitter statistics, or `None` if fewer than 2 samples exist.
    pub fn stats(&self) -> Option<HzRateStats> {
        let n = self.deltas.len();
        if n == 0 {
            return None;
        }
        let mut sum = 0.0;
        let mut min_dt = f64::INFINITY;
        let mut max_dt = 0.0_f64;
        for &dt in &self.deltas {
            sum += dt;
            min_dt = min_dt.min(dt);
            max_dt = max_dt.max(dt);
        }
        let mean = sum / n as f64;
        let var = self.deltas.iter().map(|&dt| (dt - mean).powi(2)).sum::<f64>() / n as f64;
        let hz = if mean > 0.0 { 1.0 / mean } else { f64::INFINITY };
        Some(HzRateStats { hz, min_dt_s: min_dt, max_dt_s: max_dt, std_dt_s: var.sqrt(), sample_count: n + 1 })
    }

    /// Returns `true` if no sample arrived or `now_s - last_ts_s > stale_timeout_s`.
    pub fn is_stale(&self, now_s: f64) -> Result<bool, RateMonitorError> {
        if !now_s.is_finite() {
            return Err(RateMonitorError::NonFiniteTimestamp);
        }
        Ok(self.last_ts_s.map_or(true, |last| (now_s - last) > self.stale_timeout_s))
    }
}
