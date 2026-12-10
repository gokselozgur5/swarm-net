//! 4-timestamp NTP/PTP clock offset and min-delay jitter filter.

/// Four-timestamp NTP/PTP exchange sample in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NtpSample {
    pub t1_originate: f64,
    pub t2_receive: f64,
    pub t3_transmit: f64,
    pub t4_destination: f64,
}

/// Estimated peer clock offset and round-trip delay in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NtpEstimate {
    pub offset_sec: f64,
    pub rtt_sec: f64,
}

/// Sliding min-delay filter configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NtpFilterConfig {
    pub window_size: usize,
    pub max_rtt_sec: f64,
}

impl Default for NtpFilterConfig {
    fn default() -> Self {
        Self { window_size: 8, max_rtt_sec: 1.0 }
    }
}

/// Validation and configuration errors for NTP/PTP synchronization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NtpSyncError {
    InvalidTimestamp,
    NonMonotonicLocal,
    NonMonotonicPeer,
    NegativeRtt,
    InvalidConfig,
}

/// Validate a 4-timestamp sample for finiteness, monotonicity, and non-negative RTT.
pub fn validate_sample(s: &NtpSample) -> Result<(), NtpSyncError> {
    if ![s.t1_originate, s.t2_receive, s.t3_transmit, s.t4_destination]
        .iter()
        .all(|v| v.is_finite())
    {
        return Err(NtpSyncError::InvalidTimestamp);
    }
    if s.t4_destination < s.t1_originate {
        return Err(NtpSyncError::NonMonotonicLocal);
    }
    if s.t3_transmit < s.t2_receive {
        return Err(NtpSyncError::NonMonotonicPeer);
    }
    let rtt = (s.t4_destination - s.t1_originate) - (s.t3_transmit - s.t2_receive);
    if rtt < 0.0 {
        return Err(NtpSyncError::NegativeRtt);
    }
    Ok(())
}

use std::collections::VecDeque;

/// Compute 4-timestamp NTP/PTP round-trip delay and peer clock offset.
pub fn compute_estimate(s: &NtpSample) -> Result<NtpEstimate, NtpSyncError> {
    validate_sample(s)?;
    let rtt_sec = (s.t4_destination - s.t1_originate) - (s.t3_transmit - s.t2_receive);
    let offset_sec = ((s.t2_receive - s.t1_originate) + (s.t3_transmit - s.t4_destination)) * 0.5;
    Ok(NtpEstimate { offset_sec, rtt_sec })
}

/// Sliding min-delay jitter filter selecting the lowest-RTT estimate.
#[derive(Debug, Clone)]
pub struct MinDelayFilter {
    config: NtpFilterConfig,
    window: VecDeque<NtpEstimate>,
}

impl MinDelayFilter {
    /// Create a new filter after validating window size and max RTT.
    pub fn new(config: NtpFilterConfig) -> Result<Self, NtpSyncError> {
        if config.window_size == 0 || !config.max_rtt_sec.is_finite() || config.max_rtt_sec <= 0.0 {
            return Err(NtpSyncError::InvalidConfig);
        }
        Ok(Self { config, window: VecDeque::with_capacity(config.window_size) })
    }

    /// Push a sample; samples exceeding max_rtt_sec are ignored and return Ok(None).
    pub fn push(&mut self, s: &NtpSample) -> Result<Option<NtpEstimate>, NtpSyncError> {
        let est = compute_estimate(s)?;
        if est.rtt_sec > self.config.max_rtt_sec {
            return Ok(None);
        }
        if self.window.len() == self.config.window_size {
            self.window.pop_front();
        }
        self.window.push_back(est);
        Ok(self.best())
    }

    /// Return the estimate with minimum RTT in the current window.
    pub fn best(&self) -> Option<NtpEstimate> {
        self.window.iter().copied().min_by(|a, b| a.rtt_sec.total_cmp(&b.rtt_sec))
    }

    pub fn len(&self) -> usize {
        self.window.len()
    }

    pub fn is_empty(&self) -> bool {
        self.window.is_empty()
    }
}
