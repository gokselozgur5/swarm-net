//! Hamming-windowed sinc linear-phase FIR low-pass filter.

/// Errors returned by FIR filter configuration and processing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FirFilterError {
    /// Sample rate must be finite and strictly positive.
    InvalidSampleRate,
    /// Cutoff frequency must be finite, strictly positive, and below Nyquist.
    InvalidCutoffFrequency,
    /// Tap count must be an odd integer >= 3.
    InvalidTapCount,
    /// Input sample must be finite.
    NonFiniteSample,
}

/// Configuration for a Hamming-windowed sinc low-pass FIR filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirFilterConfig {
    pub sample_rate_hz: f64,
    pub cutoff_hz: f64,
    pub num_taps: usize,
}

impl FirFilterConfig {
    /// Validate filter parameters against Nyquist and odd-tap constraints.
    pub fn validate(&self) -> Result<(), FirFilterError> {
        if !self.sample_rate_hz.is_finite() || self.sample_rate_hz <= 0.0 {
            return Err(FirFilterError::InvalidSampleRate);
        }
        let nyquist = 0.5 * self.sample_rate_hz;
        if !self.cutoff_hz.is_finite() || self.cutoff_hz <= 0.0 || self.cutoff_hz >= nyquist {
            return Err(FirFilterError::InvalidCutoffFrequency);
        }
        if self.num_taps < 3 || self.num_taps % 2 == 0 {
            return Err(FirFilterError::InvalidTapCount);
        }
        Ok(())
    }
}

/// Linear-phase Hamming-windowed sinc FIR low-pass filter with circular buffer.
#[derive(Debug, Clone)]
pub struct FirWindowFilter {
    taps: Vec<f64>,
    buffer: Vec<f64>,
    head: usize,
}

impl FirWindowFilter {
    /// Design a unity-DC-gain Hamming-windowed sinc FIR filter.
    pub fn new(config: FirFilterConfig) -> Result<Self, FirFilterError> {
        config.validate()?;
        let n = config.num_taps;
        let m = (n - 1) as f64 / 2.0;
        let fc = config.cutoff_hz / config.sample_rate_hz;
        let mut taps = Vec::with_capacity(n);
        let mut sum = 0.0;
        for i in 0..n {
            let k = i as f64 - m;
            let sinc = if k == 0.0 {
                2.0 * fc
            } else {
                let angle = 2.0 * std::f64::consts::PI * fc * k;
                angle.sin() / (std::f64::consts::PI * k)
            };
            let w = 0.54 - 0.46 * (2.0 * std::f64::consts::PI * i as f64 / (n - 1) as f64).cos();
            let val = sinc * w;
            sum += val;
            taps.push(val);
        }
        for t in &mut taps {
            *t /= sum;
        }
        Ok(Self {
            taps,
            buffer: vec![0.0; n],
            head: 0,
        })
    }

    /// Return the normalized FIR tap coefficients.
    pub fn taps(&self) -> &[f64] {
        &self.taps
    }

    /// Push one finite sample into the circular buffer and return the filtered output.
    pub fn step(&mut self, sample: f64) -> Result<f64, FirFilterError> {
        if !sample.is_finite() {
            return Err(FirFilterError::NonFiniteSample);
        }
        let n = self.taps.len();
        self.buffer[self.head] = sample;
        let mut acc = 0.0;
        for (i, &tap) in self.taps.iter().enumerate() {
            let idx = (self.head + n - i) % n;
            acc += tap * self.buffer[idx];
        }
        self.head = (self.head + 1) % n;
        Ok(acc)
    }

    /// Zero the circular delay line and reset the write head.
    pub fn reset(&mut self) {
        self.buffer.fill(0.0);
        self.head = 0;
    }
}
