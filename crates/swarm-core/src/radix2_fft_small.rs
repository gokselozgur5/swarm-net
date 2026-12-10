//! In-place iterative Cooley-Tukey radix-2 FFT and rotor vibration peak detector.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Complex {
    pub re: f64,
    pub im: f64,
}

impl Complex {
    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FftError {
    EmptyInput,
    NotPowerOfTwo,
    NonFiniteInput,
    InvalidSampleRate,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PeakFrequency {
    pub bin_index: usize,
    pub frequency_hz: f64,
    pub magnitude: f64,
}

pub fn validate_fft_input(buf: &[Complex]) -> Result<(), FftError> {
    if buf.is_empty() {
        return Err(FftError::EmptyInput);
    }
    if !buf.len().is_power_of_two() {
        return Err(FftError::NotPowerOfTwo);
    }
    if buf.iter().any(|c| !c.re.is_finite() || !c.im.is_finite()) {
        return Err(FftError::NonFiniteInput);
    }
    Ok(())
}

pub fn validate_sample_rate(sample_rate_hz: f64) -> Result<(), FftError> {
    if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
        return Err(FftError::InvalidSampleRate);
    }
    Ok(())
}

pub fn fft_in_place(buf: &mut [Complex], inverse: bool) -> Result<(), FftError> {
    validate_fft_input(buf)?;
    let n = buf.len();
    let bits = n.trailing_zeros();
    for i in 0..n {
        let j = i.reverse_bits() >> (usize::BITS - bits);
        if i < j {
            buf.swap(i, j);
        }
    }
    let sign = if inverse { 1.0 } else { -1.0 };
    let mut len = 2;
    while len <= n {
        let half = len / 2;
        let angle = sign * 2.0 * std::f64::consts::PI / (len as f64);
        let wlen = Complex::new(angle.cos(), angle.sin());
        for start in (0..n).step_by(len) {
            let mut w = Complex::new(1.0, 0.0);
            for k in 0..half {
                let u = buf[start + k];
                let t = buf[start + k + half];
                let v = Complex::new(w.re * t.re - w.im * t.im, w.re * t.im + w.im * t.re);
                buf[start + k] = Complex::new(u.re + v.re, u.im + v.im);
                buf[start + k + half] = Complex::new(u.re - v.re, u.im - v.im);
                w = Complex::new(
                    w.re * wlen.re - w.im * wlen.im,
                    w.re * wlen.im + w.im * wlen.re,
                );
            }
        }
        len *= 2;
    }
    if inverse {
        let scale = 1.0 / (n as f64);
        for c in buf.iter_mut() {
            c.re *= scale;
            c.im *= scale;
        }
    }
    Ok(())
}

pub fn detect_peak_frequency(
    samples: &[f64],
    sample_rate_hz: f64,
) -> Result<PeakFrequency, FftError> {
    validate_sample_rate(sample_rate_hz)?;
    if samples.iter().any(|x| !x.is_finite()) {
        return Err(FftError::NonFiniteInput);
    }
    let n = samples.len();
    let mut buf: Vec<Complex> = samples
        .iter()
        .enumerate()
        .map(|(i, &x)| {
            let w = if n > 1 {
                0.5 * (1.0 - (2.0 * std::f64::consts::PI * (i as f64) / ((n - 1) as f64)).cos())
            } else {
                1.0
            };
            Complex::new(x * w, 0.0)
        })
        .collect();
    fft_in_place(&mut buf, false)?;
    let (mut best_bin, mut best_mag) = (0usize, -1.0f64);
    for (i, c) in buf.iter().take(n / 2 + 1).enumerate() {
        let mag = c.re.hypot(c.im);
        if mag > best_mag {
            best_mag = mag;
            best_bin = i;
        }
    }
    Ok(PeakFrequency {
        bin_index: best_bin,
        frequency_hz: (best_bin as f64) * sample_rate_hz / (n as f64),
        magnitude: best_mag,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fft_ifft_roundtrip() {
        let orig = vec![
            Complex::new(1.0, 0.0),
            Complex::new(2.0, -1.0),
            Complex::new(-0.5, 0.5),
            Complex::new(0.0, 3.0),
        ];
        let mut buf = orig.clone();
        fft_in_place(&mut buf, false).unwrap();
        fft_in_place(&mut buf, true).unwrap();
        for (a, b) in orig.iter().zip(buf.iter()) {
            assert!((a.re - b.re).abs() < 1e-12 && (a.im - b.im).abs() < 1e-12);
        }
    }

    #[test]
    fn test_detect_peak_frequency() {
        let fs = 64.0;
        let samples: Vec<f64> = (0..64)
            .map(|i| (2.0 * std::f64::consts::PI * 10.0 * (i as f64) / fs).sin())
            .collect();
        let peak = detect_peak_frequency(&samples, fs).unwrap();
        assert_eq!(peak.bin_index, 10);
        assert!((peak.frequency_hz - 10.0).abs() < 1e-9);
    }

    #[test]
    fn test_fft_guards() {
        assert_eq!(fft_in_place(&mut [], false), Err(FftError::EmptyInput));
        assert_eq!(
            fft_in_place(&mut [Complex::new(1.0, 0.0); 3], false),
            Err(FftError::NotPowerOfTwo)
        );
        assert_eq!(
            fft_in_place(&mut [Complex::new(f64::NAN, 0.0); 2], false),
            Err(FftError::NonFiniteInput)
        );
        assert_eq!(
            detect_peak_frequency(&[1.0, 2.0], 0.0),
            Err(FftError::InvalidSampleRate)
        );
    }
}
