//! Bayesian search-and-rescue target probability-of-containment grid updater.

/// Sensor detection and false-alarm rates for Bayesian grid updates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorModel {
    pub p_detect: f64,
    pub p_false_alarm: f64,
}

impl SensorModel {
    /// Validate sensor rates are finite and within `[0.0, 1.0]`.
    pub fn validate(&self) -> Result<(), &'static str> {
        if !self.p_detect.is_finite() || !(0.0..=1.0).contains(&self.p_detect) {
            return Err("p_detect must be finite and in [0.0, 1.0]");
        }
        if !self.p_false_alarm.is_finite() || !(0.0..=1.0).contains(&self.p_false_alarm) {
            return Err("p_false_alarm must be finite and in [0.0, 1.0]");
        }
        Ok(())
    }
}

/// Uniformly initialized 2D probability-of-containment grid.
#[derive(Debug, Clone, PartialEq)]
pub struct SarProbabilityMap {
    rows: usize,
    cols: usize,
    probs: Vec<f64>,
}

impl SarProbabilityMap {
    /// Create a uniform probability map with non-zero dimensions.
    pub fn new(rows: usize, cols: usize) -> Result<Self, &'static str> {
        if rows == 0 || cols == 0 {
            return Err("grid dimensions must be non-zero");
        }
        let n = rows.checked_mul(cols).ok_or("grid dimensions overflow")?;
        let uniform = 1.0 / (n as f64);
        Ok(Self {
            rows,
            cols,
            probs: vec![uniform; n],
        })
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    pub fn cols(&self) -> usize {
        self.cols
    }

    pub fn probabilities(&self) -> &[f64] {
        &self.probs
    }
}
