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
