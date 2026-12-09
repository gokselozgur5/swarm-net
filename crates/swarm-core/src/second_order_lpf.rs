//! 2nd-order critically-damped PT2 low-pass filter for gyro and D-term denoising.

use std::f64::consts::PI;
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
            k: Self::compute_pt2_gain(cutoff_hz, dt_sec),
            state1: 0.0,
            state2: 0.0,
        })
    }

    /// Computes the cascaded PT1 gain for a -3 dB cutoff at `cutoff_hz`.
    pub fn compute_pt2_gain(cutoff_hz: f64, dt_sec: f64) -> f64 {
        let correction = 1.0 / (2.0_f64.sqrt() - 1.0).sqrt();
        let rc = 1.0 / (2.0 * PI * cutoff_hz * correction);
        dt_sec / (rc + dt_sec)
    }

    /// Advances the filter by one sample, ignoring non-finite inputs.
    pub fn step(&mut self, input: f64) -> f64 {
        if !input.is_finite() {
            return self.state2;
        }
        self.state1 += self.k * (input - self.state1);
        self.state2 += self.k * (self.state1 - self.state2);
        self.state2
    }

    /// Resets both internal stages to `value` if finite.
    pub fn reset(&mut self, value: f64) {
        if value.is_finite() {
            self.state1 = value;
            self.state2 = value;
        }
    }

    /// Dynamically retunes the cutoff frequency without resetting filter state.
    pub fn set_cutoff_hz(&mut self, cutoff_hz: f64) -> Result<(), SecondOrderLpfError> {
        if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 {
            return Err(SecondOrderLpfError::InvalidCutoffHz(cutoff_hz));
        }
        self.cutoff_hz = cutoff_hz;
        self.k = Self::compute_pt2_gain(cutoff_hz, self.dt_sec);
        Ok(())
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_params() {
        for bad in [0.0, -5.0, f64::NAN, f64::INFINITY] {
            assert!(matches!(
                SecondOrderLpf::new(bad, 0.001),
                Err(SecondOrderLpfError::InvalidCutoffHz(_))
            ));
            assert!(matches!(
                SecondOrderLpf::new(100.0, bad),
                Err(SecondOrderLpfError::InvalidDtSec(_))
            ));
        }
    }

    #[test]
    fn step_response_converges_without_overshoot() {
        let mut lpf = SecondOrderLpf::new(100.0, 0.0005).unwrap();
        let mut prev = 0.0;
        for _ in 0..200 {
            let out = lpf.step(100.0);
            assert!(out >= prev && out <= 100.0);
            prev = out;
        }
        assert!((lpf.output() - 100.0).abs() < 1e-3);
    }

    #[test]
    fn dynamic_retune_preserves_state_and_updates_gain() {
        let mut lpf = SecondOrderLpf::new(80.0, 0.0005).unwrap();
        let k_low = lpf.gain();
        let mid = lpf.step(50.0);
        assert!(lpf.set_cutoff_hz(200.0).is_ok());
        assert!(lpf.gain() > k_low);
        assert_eq!(lpf.output(), mid);
        assert_eq!(
            lpf.set_cutoff_hz(-1.0),
            Err(SecondOrderLpfError::InvalidCutoffHz(-1.0))
        );
    }

    #[test]
    fn ignores_non_finite_input_and_resets() {
        let mut lpf = SecondOrderLpf::new(100.0, 0.001).unwrap();
        let v = lpf.step(25.0);
        assert_eq!(lpf.step(f64::NAN), v);
        assert_eq!(lpf.step(f64::INFINITY), v);
        lpf.reset(42.0);
        assert_eq!(lpf.output(), 42.0);
    }
}
