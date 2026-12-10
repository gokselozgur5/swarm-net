//! Numerically-stable streaming Welford online statistics and Chan parallel-merge.

use std::fmt;

/// Errors returned by [`WelfordStats`] operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WelfordError {
    /// Input sample was NaN or infinite.
    NonFiniteInput,
    /// Not enough samples to compute the requested statistic.
    InsufficientSamples,
}

impl fmt::Display for WelfordError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "sample must be finite"),
            Self::InsufficientSamples => write!(f, "insufficient samples"),
        }
    }
}

impl std::error::Error for WelfordError {}

/// Streaming Welford accumulator for mean, variance, min, and max.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WelfordStats {
    count: u64,
    mean: f64,
    m2: f64,
    min: f64,
    max: f64,
}

impl Default for WelfordStats {
    fn default() -> Self {
        Self::new()
    }
}

impl WelfordStats {
    /// Creates an empty [`WelfordStats`] accumulator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            count: 0,
            mean: 0.0,
            m2: 0.0,
            min: f64::INFINITY,
            max: f64::NEG_INFINITY,
        }
    }

    /// Returns the number of accumulated samples.
    #[must_use]
    pub const fn count(&self) -> u64 {
        self.count
    }

    /// Returns `true` if no samples have been accumulated.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Accumulates a single finite sample using Welford's online algorithm.
    pub fn update(&mut self, value: f64) -> Result<(), WelfordError> {
        let x = validate_finite(value)?;
        self.count += 1;
        let delta = x - self.mean;
        self.mean += delta / (self.count as f64);
        let delta2 = x - self.mean;
        self.m2 += delta * delta2;
        if x < self.min {
            self.min = x;
        }
        if x > self.max {
            self.max = x;
        }
        Ok(())
    }

    /// Returns the running mean, or `InsufficientSamples` if empty.
    pub fn mean(&self) -> Result<f64, WelfordError> {
        if self.count == 0 {
            Err(WelfordError::InsufficientSamples)
        } else {
            Ok(self.mean)
        }
    }

    /// Returns the minimum observed sample, or `InsufficientSamples` if empty.
    pub fn min(&self) -> Result<f64, WelfordError> {
        if self.count == 0 {
            Err(WelfordError::InsufficientSamples)
        } else {
            Ok(self.min)
        }
    }

    /// Returns the maximum observed sample, or `InsufficientSamples` if empty.
    pub fn max(&self) -> Result<f64, WelfordError> {
        if self.count == 0 {
            Err(WelfordError::InsufficientSamples)
        } else {
            Ok(self.max)
        }
    }

    /// Returns the population variance (`m2 / count`), or `InsufficientSamples` if empty.
    pub fn population_variance(&self) -> Result<f64, WelfordError> {
        if self.count == 0 {
            Err(WelfordError::InsufficientSamples)
        } else {
            Ok((self.m2 / (self.count as f64)).max(0.0))
        }
    }

    /// Returns the sample variance (`m2 / (count - 1)`), or `InsufficientSamples` if `count < 2`.
    pub fn sample_variance(&self) -> Result<f64, WelfordError> {
        if self.count < 2 {
            Err(WelfordError::InsufficientSamples)
        } else {
            Ok((self.m2 / ((self.count - 1) as f64)).max(0.0))
        }
    }

    /// Returns the population standard deviation.
    pub fn population_std_dev(&self) -> Result<f64, WelfordError> {
        Ok(self.population_variance()?.sqrt())
    }

    /// Returns the sample standard deviation.
    pub fn sample_std_dev(&self) -> Result<f64, WelfordError> {
        Ok(self.sample_variance()?.sqrt())
    }

    /// Merges two accumulators using Chan's parallel-merge formula.
    #[must_use]
    pub fn merge(&self, other: &Self) -> Self {
        if self.count == 0 {
            return *other;
        }
        if other.count == 0 {
            return *self;
        }
        let n_a = self.count as f64;
        let n_b = other.count as f64;
        let total = n_a + n_b;
        let delta = other.mean - self.mean;
        let mean = self.mean + delta * (n_b / total);
        let m2 = self.m2 + other.m2 + delta * delta * (n_a * n_b / total);
        Self {
            count: self.count + other.count,
            mean,
            m2,
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }
}

pub(crate) fn validate_finite(value: f64) -> Result<f64, WelfordError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(WelfordError::NonFiniteInput)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guards_empty_and_single_sample() {
        let mut stats = WelfordStats::new();
        assert!(stats.is_empty());
        assert_eq!(stats.mean(), Err(WelfordError::InsufficientSamples));
        assert_eq!(
            stats.sample_variance(),
            Err(WelfordError::InsufficientSamples)
        );
        stats.update(4.0).unwrap();
        assert_eq!(stats.count(), 1);
        assert_eq!(stats.population_variance(), Ok(0.0));
        assert_eq!(
            stats.sample_variance(),
            Err(WelfordError::InsufficientSamples)
        );
    }

    #[test]
    fn rejects_non_finite_inputs() {
        let mut stats = WelfordStats::new();
        assert_eq!(stats.update(f64::NAN), Err(WelfordError::NonFiniteInput));
        assert_eq!(
            stats.update(f64::INFINITY),
            Err(WelfordError::NonFiniteInput)
        );
        assert_eq!(
            stats.update(f64::NEG_INFINITY),
            Err(WelfordError::NonFiniteInput)
        );
        assert!(stats.is_empty());
    }

    #[test]
    fn computes_exact_statistics_and_chan_merge() {
        let samples = [2.0, 4.0, 4.0, 4.0, 5.0, 5.0, 7.0, 9.0];
        let mut full = WelfordStats::new();
        let (mut left, mut right) = (WelfordStats::new(), WelfordStats::new());
        for (i, &x) in samples.iter().enumerate() {
            full.update(x).unwrap();
            if i < 3 {
                left.update(x).unwrap();
            } else {
                right.update(x).unwrap();
            }
        }
        assert!((full.mean().unwrap() - 5.0).abs() < 1e-12);
        assert!((full.population_variance().unwrap() - 4.0).abs() < 1e-12);
        assert!((full.population_std_dev().unwrap() - 2.0).abs() < 1e-12);
        assert!((full.sample_variance().unwrap() - (32.0 / 7.0)).abs() < 1e-12);
        assert_eq!(full.min(), Ok(2.0));
        assert_eq!(full.max(), Ok(9.0));

        let merged = left.merge(&right);
        assert_eq!(merged.count(), full.count());
        assert!((merged.mean().unwrap() - full.mean().unwrap()).abs() < 1e-12);
        assert!(
            (merged.population_variance().unwrap() - full.population_variance().unwrap()).abs()
                < 1e-12
        );
        assert_eq!(merged.min(), full.min());
        assert_eq!(merged.max(), full.max());
    }
}
