//! Fixed-width bounded-range streaming histogram for UAV loop-latency telemetry.

/// Configuration and state for a fixed-width streaming histogram.
#[derive(Debug, Clone, PartialEq)]
pub struct StreamingHistogram {
    min_val: f64,
    max_val: f64,
    bin_width: f64,
    bins: Vec<u64>,
    underflow: u64,
    overflow: u64,
    total_count: u64,
}

impl StreamingHistogram {
    /// Creates a new histogram over `[min_val, max_val)` with `num_bins` equal-width buckets.
    pub fn new(min_val: f64, max_val: f64, num_bins: usize) -> Result<Self, &'static str> {
        if !min_val.is_finite() || !max_val.is_finite() {
            return Err("min_val and max_val must be finite");
        }
        if min_val >= max_val {
            return Err("min_val must be strictly less than max_val");
        }
        if num_bins == 0 {
            return Err("num_bins must be greater than zero");
        }
        let bin_width = (max_val - min_val) / (num_bins as f64);
        Ok(Self {
            min_val,
            max_val,
            bin_width,
            bins: vec![0; num_bins],
            underflow: 0,
            overflow: 0,
            total_count: 0,
        })
    }

    /// Records a finite sample into the appropriate bucket, underflow, or overflow counter.
    pub fn record(&mut self, value: f64) -> Result<(), &'static str> {
        if !value.is_finite() {
            return Err("sample value must be finite");
        }
        self.total_count += 1;
        if value < self.min_val {
            self.underflow += 1;
        } else if value >= self.max_val {
            self.overflow += 1;
        } else {
            let idx = ((value - self.min_val) / self.bin_width) as usize;
            let clamped = idx.min(self.bins.len() - 1);
            self.bins[clamped] += 1;
        }
        Ok(())
    }

    /// Returns the linear-interpolated quantile for `q` in `[0.0, 1.0]`, or `None` if empty/invalid.
    pub fn quantile(&self, q: f64) -> Option<f64> {
        if !q.is_finite() || !(0.0..=1.0).contains(&q) || self.total_count == 0 {
            return None;
        }
        let target = q * (self.total_count as f64);
        let mut cumulative = self.underflow as f64;
        if target <= cumulative {
            return Some(self.min_val);
        }
        for (i, &count) in self.bins.iter().enumerate() {
            let next = cumulative + (count as f64);
            if target <= next && count > 0 {
                let frac = (target - cumulative) / (count as f64);
                return Some(self.min_val + ((i as f64) + frac) * self.bin_width);
            }
            cumulative = next;
        }
        Some(self.max_val)
    }

    pub fn total_count(&self) -> u64 {
        self.total_count
    }

    pub fn underflow(&self) -> u64 {
        self.underflow
    }

    pub fn overflow(&self) -> u64 {
        self.overflow
    }

    pub fn bins(&self) -> &[u64] {
        &self.bins
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config() {
        assert!(StreamingHistogram::new(f64::NAN, 10.0, 5).is_err());
        assert!(StreamingHistogram::new(0.0, f64::INFINITY, 5).is_err());
        assert!(StreamingHistogram::new(10.0, 5.0, 5).is_err());
        assert!(StreamingHistogram::new(0.0, 10.0, 0).is_err());
    }

    #[test]
    fn records_buckets_underflow_and_overflow() {
        let mut h = StreamingHistogram::new(0.0, 10.0, 2).unwrap();
        assert!(h.record(f64::NAN).is_err());
        h.record(-1.0).unwrap();
        h.record(2.5).unwrap();
        h.record(7.5).unwrap();
        h.record(10.0).unwrap();
        assert_eq!(h.total_count(), 4);
        assert_eq!(h.underflow(), 1);
        assert_eq!(h.overflow(), 1);
        assert_eq!(h.bins(), &[1, 1]);
    }

    #[test]
    fn computes_linear_interpolated_quantiles() {
        let mut h = StreamingHistogram::new(0.0, 100.0, 10).unwrap();
        assert_eq!(h.quantile(0.5), None);
        for i in 0..10 {
            h.record((i as f64) * 10.0 + 5.0).unwrap();
        }
        assert!((h.quantile(0.5).unwrap() - 50.0).abs() < 1e-9);
        assert!((h.quantile(0.95).unwrap() - 95.0).abs() < 1e-9);
        assert_eq!(h.quantile(1.5), None);
    }
}
