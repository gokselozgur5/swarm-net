//! 2nd-order Direct Form II transposed biquad notch filter for IMU gyro noise.

use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotchError {
    InvalidSampleRate,
    InvalidCenterFrequency,
    InvalidQFactor,
    InvalidInput,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BiquadNotchConfig {
    pub sample_rate_hz: f64,
    pub center_freq_hz: f64,
    pub q_factor: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BiquadNotchFilter {
    sample_rate_hz: f64,
    center_freq_hz: f64,
    q_factor: f64,
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

pub(crate) fn validate_params(
    sample_rate_hz: f64,
    center_freq_hz: f64,
    q_factor: f64,
) -> Result<(), NotchError> {
    if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
        return Err(NotchError::InvalidSampleRate);
    }
    if !center_freq_hz.is_finite()
        || center_freq_hz <= 0.0
        || center_freq_hz >= 0.5 * sample_rate_hz
    {
        return Err(NotchError::InvalidCenterFrequency);
    }
    if !q_factor.is_finite() || q_factor <= 0.0 {
        return Err(NotchError::InvalidQFactor);
    }
    Ok(())
}

impl BiquadNotchFilter {
    pub fn new(config: BiquadNotchConfig) -> Result<Self, NotchError> {
        validate_params(
            config.sample_rate_hz,
            config.center_freq_hz,
            config.q_factor,
        )?;
        let mut filter = Self {
            sample_rate_hz: config.sample_rate_hz,
            center_freq_hz: config.center_freq_hz,
            q_factor: config.q_factor,
            b0: 1.0,
            b1: 0.0,
            b2: 1.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        };
        filter.compute_coefficients();
        Ok(filter)
    }

    pub fn retune(&mut self, center_freq_hz: f64, q_factor: f64) -> Result<(), NotchError> {
        validate_params(self.sample_rate_hz, center_freq_hz, q_factor)?;
        self.center_freq_hz = center_freq_hz;
        self.q_factor = q_factor;
        self.compute_coefficients();
        Ok(())
    }

    pub fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }

    pub fn step(&mut self, x: f64) -> Result<f64, NotchError> {
        if !x.is_finite() {
            return Err(NotchError::InvalidInput);
        }
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        Ok(y)
    }

    fn compute_coefficients(&mut self) {
        let omega = 2.0 * PI * self.center_freq_hz / self.sample_rate_hz;
        let alpha = omega.sin() / (2.0 * self.q_factor);
        let a0 = 1.0 + alpha;
        let cos_term = (-2.0 * omega.cos()) / a0;
        self.b0 = 1.0 / a0;
        self.b1 = cos_term;
        self.b2 = 1.0 / a0;
        self.a1 = cos_term;
        self.a2 = (1.0 - alpha) / a0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_params_and_inputs() {
        assert_eq!(
            BiquadNotchFilter::new(BiquadNotchConfig {
                sample_rate_hz: 0.0,
                center_freq_hz: 50.0,
                q_factor: 2.0
            }),
            Err(NotchError::InvalidSampleRate)
        );
        assert_eq!(
            BiquadNotchFilter::new(BiquadNotchConfig {
                sample_rate_hz: 1000.0,
                center_freq_hz: 500.0,
                q_factor: 2.0
            }),
            Err(NotchError::InvalidCenterFrequency)
        );
        assert_eq!(
            BiquadNotchFilter::new(BiquadNotchConfig {
                sample_rate_hz: 1000.0,
                center_freq_hz: 100.0,
                q_factor: f64::NAN
            }),
            Err(NotchError::InvalidQFactor)
        );
        let mut f = BiquadNotchFilter::new(BiquadNotchConfig {
            sample_rate_hz: 1000.0,
            center_freq_hz: 100.0,
            q_factor: 4.0,
        })
        .unwrap();
        assert_eq!(f.step(f64::INFINITY), Err(NotchError::InvalidInput));
    }

    #[test]
    fn attenuates_notch_frequency_and_passes_dc() {
        let mut f = BiquadNotchFilter::new(BiquadNotchConfig {
            sample_rate_hz: 1000.0,
            center_freq_hz: 100.0,
            q_factor: 5.0,
        })
        .unwrap();
        let mut dc_out = 0.0;
        for _ in 0..400 {
            dc_out = f.step(1.0).unwrap();
        }
        assert!((dc_out - 1.0).abs() < 1e-6);

        f.reset();
        let mut peak = 0.0_f64;
        for n in 0..600 {
            let x = (2.0 * PI * 100.0 * (n as f64) / 1000.0).sin();
            let y = f.step(x).unwrap();
            if n >= 400 {
                peak = peak.max(y.abs());
            }
        }
        assert!(peak < 0.02, "expected strong attenuation, got peak={peak}");
    }

    #[test]
    fn retune_shifts_notch_frequency() {
        let mut f = BiquadNotchFilter::new(BiquadNotchConfig {
            sample_rate_hz: 1000.0,
            center_freq_hz: 100.0,
            q_factor: 5.0,
        })
        .unwrap();
        f.retune(250.0, 5.0).unwrap();
        let mut peak = 0.0_f64;
        for n in 0..600 {
            let x = (2.0 * PI * 250.0 * (n as f64) / 1000.0).sin();
            let y = f.step(x).unwrap();
            if n >= 400 {
                peak = peak.max(y.abs());
            }
        }
        assert!(peak < 0.02, "expected retuned attenuation, got peak={peak}");
    }
}
