//! Swarm NTP/PTP-style clock offset, RTT, outlier rejection, and drift estimation.

/// Errors returned by clock synchronization calculations and filter operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClockSyncError {
    NonFiniteInput,
    InvalidTimestampOrder,
    NegativeRtt,
    ExcessiveRtt,
    OutlierRejected,
    InsufficientSamples,
    InvalidConfig(&'static str),
}

/// Four-timestamp NTP/PTP handshake exchange in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimestampExchange {
    pub t1_tx_s: f64,
    pub t2_rx_s: f64,
    pub t3_tx_s: f64,
    pub t4_rx_s: f64,
}

/// Derived delay and clock offset from a single handshake exchange.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockSample {
    pub local_midpoint_s: f64,
    pub remote_midpoint_s: f64,
    pub rtt_s: f64,
    pub one_way_delay_s: f64,
    pub offset_s: f64,
}

fn ensure_finite(values: &[f64]) -> Result<(), ClockSyncError> {
    if values.iter().any(|v| !v.is_finite()) {
        return Err(ClockSyncError::NonFiniteInput);
    }
    Ok(())
}
