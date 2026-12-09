//! 2nd-order critically-damped PT2 low-pass filter for gyro and D-term denoising.

use std::fmt;

/// Error returned when configuring or updating a [`SecondOrderLpf`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SecondOrderLpfError {
    InvalidCutoffHz(f64),
    InvalidDtSec(f64),
}

impl fmt::Display for SecondOrderLpfError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidCutoffHz(hz) => write!(f, "invalid cutoff frequency: {hz}"),
            Self::InvalidDtSec(dt) => write!(f, "invalid sample interval dt: {dt}"),
        }
    }
}

impl std::error::Error for SecondOrderLpfError {}

/// 2nd-order critically-damped PT2 low-pass filter with dynamic cutoff retuning.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SecondOrderLpf {
    cutoff_hz: f64,
    dt_sec: f64,
    k: f64,
    state1: f64,
    state2: f64,
}

impl SecondOrderLpf {
    /// Creates a new PT2 filter after validating `cutoff_hz` and `dt_sec`.
    pub fn new(cutoff_hz: f64, dt_sec: f64) -> Result<Self, SecondOrderLpfError> {
        if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 {
            return Err(SecondOrderLpfError::InvalidCutoffHz(cutoff_hz));
        }
        if !dt_sec.is_finite() || dt_sec <= 0.0 {
            return Err(SecondOrderLpfError::InvalidDtSec(dt_sec));
        }
        Ok(Self {
            cutoff_hz,
            dt_sec,
            k: 0.0,
            state1: 0.0,
            state2: 0.0,
        })
    }

    pub fn cutoff_hz(&self) -> f64 {
        self.cutoff_hz
    }

    pub fn dt_sec(&self) -> f64 {
        self.dt_sec
    }

    pub fn gain(&self) -> f64 {
        self.k
    }

    pub fn output(&self) -> f64 {
        self.state2
    }
}
