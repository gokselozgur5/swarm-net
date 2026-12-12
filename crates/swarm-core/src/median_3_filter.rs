//! Branch-minimal 3-point and 5-point streaming median spike-rejection filter.

/// Supported streaming median window sizes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MedianWindow {
    Three,
    Five,
}

/// Errors returned by [`Median3Filter`] on invalid sensor input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MedianFilterError {
    NonFiniteInput,
}

/// Streaming median filter for high-rate 1 kHz IMU, barometer, and sonar samples.
#[derive(Debug, Clone)]
pub struct Median3Filter {
    window: MedianWindow,
    buf: [f64; 5],
    head: usize,
    count: usize,
    last_valid: Option<f64>,
}

impl Median3Filter {
    /// Creates a new streaming median filter for the given window size.
    pub fn new(window: MedianWindow) -> Self {
        Self {
            window,
            buf: [0.0; 5],
            head: 0,
            count: 0,
            last_valid: None,
        }
    }

    /// Validates that an incoming sample is finite.
    pub fn validate_sample(sample: f64) -> Result<f64, MedianFilterError> {
        if sample.is_finite() {
            Ok(sample)
        } else {
            Err(MedianFilterError::NonFiniteInput)
        }
    }

    /// Resets the internal ring buffer and sample history.
    pub fn reset(&mut self) {
        self.buf = [0.0; 5];
        self.head = 0;
        self.count = 0;
        self.last_valid = None;
    }

    /// Returns the most recent filtered output, if any.
    pub fn last_valid(&self) -> Option<f64> {
        self.last_valid
    }

    /// Pushes one sample and returns the streaming median.
    pub fn update(&mut self, sample: f64) -> Result<f64, MedianFilterError> {
        let val = Self::validate_sample(sample)?;
        let cap = match self.window {
            MedianWindow::Three => 3,
            MedianWindow::Five => 5,
        };
        self.buf[self.head] = val;
        self.head = (self.head + 1) % cap;
        if self.count < cap {
            self.count += 1;
        }
        let out = match self.count {
            1 => val,
            2 => 0.5 * (self.buf[0] + self.buf[1]),
            3 => median3(self.buf[0], self.buf[1], self.buf[2]),
            4 => median4(&self.buf),
            _ => median5(self.buf),
        };
        self.last_valid = Some(out);
        Ok(out)
    }
}

#[inline]
fn median3(a: f64, b: f64, c: f64) -> f64 {
    a.max(b).min(c).max(a.min(b))
}

#[inline]
fn median4(buf: &[f64; 5]) -> f64 {
    let mut ordered = [buf[0], buf[1], buf[2], buf[3]];
    ordered.sort_by(f64::total_cmp);
    0.5 * (ordered[1] + ordered[2])
}

#[inline]
fn median5(mut v: [f64; 5]) -> f64 {
    v.sort_by(f64::total_cmp);
    v[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_non_finite_inputs() {
        let mut f = Median3Filter::new(MedianWindow::Three);
        assert_eq!(f.update(f64::NAN), Err(MedianFilterError::NonFiniteInput));
        assert_eq!(
            f.update(f64::INFINITY),
            Err(MedianFilterError::NonFiniteInput)
        );
        assert_eq!(f.last_valid(), None);
    }

    #[test]
    fn three_point_spike_rejection() {
        let mut f = Median3Filter::new(MedianWindow::Three);
        assert_eq!(f.update(10.0), Ok(10.0));
        assert_eq!(f.update(1000.0), Ok(505.0));
        assert_eq!(f.update(10.2), Ok(10.2));
    }

    #[test]
    fn five_point_double_spike_rejection() {
        let mut f = Median3Filter::new(MedianWindow::Five);
        for s in [5.0, 900.0, 5.1, -800.0] {
            f.update(s).unwrap();
        }
        assert_eq!(f.update(5.2), Ok(5.1));
    }

    #[test]
    fn four_samples_use_the_even_median() {
        let mut f = Median3Filter::new(MedianWindow::Five);
        f.update(0.0).unwrap();
        f.update(0.0).unwrap();
        f.update(10.0).unwrap();
        assert_eq!(f.update(10.0), Ok(5.0));
    }

    #[test]
    fn reset_clears_history() {
        let mut f = Median3Filter::new(MedianWindow::Three);
        f.update(12.0).unwrap();
        f.reset();
        assert_eq!(f.last_valid(), None);
        assert_eq!(f.update(1.0), Ok(1.0));
    }
}
