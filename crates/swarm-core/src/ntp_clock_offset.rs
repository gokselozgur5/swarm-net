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
