//! Second-order maximally-flat Butterworth low-pass biquad IIR filter.

/// Validation errors for [`ButterworthBiquad`] construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ButterworthError {
    /// Sample rate must be finite and strictly positive.
    InvalidSampleRate,
    /// Cutoff frequency must be finite and strictly positive.
    InvalidCutoff,
    /// Cutoff frequency must be strictly below the Nyquist frequency.
    CutoffAboveNyquist,
}

/// Second-order Butterworth low-pass biquad filter (Direct Form II Transposed).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ButterworthBiquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl ButterworthBiquad {
    /// Validates filter parameters against finite, positive, and Nyquist bounds.
    pub fn validate_params(sample_rate_hz: f64, cutoff_hz: f64) -> Result<(), ButterworthError> {
        if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
            return Err(ButterworthError::InvalidSampleRate);
        }
        if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 {
            return Err(ButterworthError::InvalidCutoff);
        }
        if cutoff_hz >= 0.5 * sample_rate_hz {
            return Err(ButterworthError::CutoffAboveNyquist);
        }
        Ok(())
    }

    /// Creates a 2nd-order Butterworth low-pass filter via bilinear transform.
    pub fn new(sample_rate_hz: f64, cutoff_hz: f64) -> Result<Self, ButterworthError> {
        Self::validate_params(sample_rate_hz, cutoff_hz)?;
        let k = (std::f64::consts::PI * cutoff_hz / sample_rate_hz).tan();
        let k2 = k * k;
        let sqrt2_k = std::f64::consts::SQRT_2 * k;
        let norm = 1.0 / (1.0 + sqrt2_k + k2);
        let b0 = k2 * norm;
        Ok(Self {
            b0,
            b1: 2.0 * b0,
            b2: b0,
            a1: 2.0 * (k2 - 1.0) * norm,
            a2: (1.0 - sqrt2_k + k2) * norm,
            z1: 0.0,
            z2: 0.0,
        })
    }

    /// Processes one sample using Direct Form II Transposed.
    pub fn step(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }

    /// Resets internal delay-line state to zero.
    pub fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_params() {
        assert_eq!(
            ButterworthBiquad::new(0.0, 10.0),
            Err(ButterworthError::InvalidSampleRate)
        );
        assert_eq!(
            ButterworthBiquad::new(f64::NAN, 10.0),
            Err(ButterworthError::InvalidSampleRate)
        );
        assert_eq!(
            ButterworthBiquad::new(100.0, -1.0),
            Err(ButterworthError::InvalidCutoff)
        );
        assert_eq!(
            ButterworthBiquad::new(100.0, f64::INFINITY),
            Err(ButterworthError::InvalidCutoff)
        );
        assert_eq!(
            ButterworthBiquad::new(100.0, 50.0),
            Err(ButterworthError::CutoffAboveNyquist)
        );
    }

    #[test]
    fn dc_unity_gain_and_reset() {
        let mut f = ButterworthBiquad::new(1000.0, 50.0).unwrap();
        let first = f.step(1.0);
        for _ in 0..500 {
            f.step(1.0);
        }
        assert!((f.step(1.0) - 1.0).abs() < 1e-6);
        f.reset();
        assert!((f.step(1.0) - first).abs() < 1e-12);
    }

    #[test]
    fn cutoff_minus_3db_and_stopband_attenuation() {
        let fs = 1000.0;
        let fc = 100.0;
        let measure_amp = |freq: f64| -> f64 {
            let mut f = ButterworthBiquad::new(fs, fc).unwrap();
            let mut peak = 0.0_f64;
            for n in 0..400 {
                let x = (2.0 * std::f64::consts::PI * freq * n as f64 / fs).sin();
                let y = f.step(x);
                if n >= 200 {
                    peak = peak.max(y.abs());
                }
            }
            peak
        };
        assert!((measure_amp(fc) - std::f64::consts::FRAC_1_SQRT_2).abs() < 0.02);
        assert!(measure_amp(400.0) < 0.05);
    }
}
