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

impl TimestampExchange {
    /// Creates and validates a four-timestamp exchange.
    pub fn new(t1_tx_s: f64, t2_rx_s: f64, t3_tx_s: f64, t4_rx_s: f64) -> Result<Self, ClockSyncError> {
        let exchange = Self { t1_tx_s, t2_rx_s, t3_tx_s, t4_rx_s };
        exchange.validate()?;
        Ok(exchange)
    }

    /// Validates that timestamps are finite and monotonically ordered per clock.
    pub fn validate(&self) -> Result<(), ClockSyncError> {
        ensure_finite(&[self.t1_tx_s, self.t2_rx_s, self.t3_tx_s, self.t4_rx_s])?;
        if self.t4_rx_s < self.t1_tx_s || self.t3_tx_s < self.t2_rx_s {
            return Err(ClockSyncError::InvalidTimestampOrder);
        }
        Ok(())
    }
}

/// Computes round-trip delay and clock offset from a four-timestamp handshake.
///
/// Offset uses the convention `remote_time = local_time + offset_s`.
pub fn compute_exchange_sample(exchange: TimestampExchange) -> Result<ClockSample, ClockSyncError> {
    exchange.validate()?;
    let rtt_s = (exchange.t4_rx_s - exchange.t1_tx_s) - (exchange.t3_tx_s - exchange.t2_rx_s);
    if rtt_s < 0.0 {
        return Err(ClockSyncError::NegativeRtt);
    }
    let offset_s = 0.5 * ((exchange.t2_rx_s - exchange.t1_tx_s) + (exchange.t3_tx_s - exchange.t4_rx_s));
    let local_midpoint_s = 0.5 * (exchange.t1_tx_s + exchange.t4_rx_s);
    let remote_midpoint_s = 0.5 * (exchange.t2_rx_s + exchange.t3_tx_s);
    Ok(ClockSample {
        local_midpoint_s,
        remote_midpoint_s,
        rtt_s,
        one_way_delay_s: 0.5 * rtt_s,
        offset_s,
    })
}
