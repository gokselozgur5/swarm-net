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
}
