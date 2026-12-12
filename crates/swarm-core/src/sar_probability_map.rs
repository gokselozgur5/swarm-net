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

    /// Update grid probabilities using Bayes' rule for a cell observation.
    pub fn update(
        &mut self,
        row: usize,
        col: usize,
        detected: bool,
        sensor: SensorModel,
    ) -> Result<(), &'static str> {
        sensor.validate()?;
        if row >= self.rows || col >= self.cols {
            return Err("cell coordinates out of bounds");
        }
        let target_idx = row * self.cols + col;
        let (l_target, l_other) = if detected {
            (sensor.p_detect, sensor.p_false_alarm)
        } else {
            (1.0 - sensor.p_detect, 1.0 - sensor.p_false_alarm)
        };
        let mut total = 0.0;
        for (idx, p) in self.probs.iter_mut().enumerate() {
            *p *= if idx == target_idx { l_target } else { l_other };
            total += *p;
        }
        if !total.is_finite() || total <= 0.0 {
            return Err("posterior probability mass collapsed to zero");
        }
        for p in &mut self.probs {
            *p /= total;
        }
        Ok(())
    }

    /// Return `(row, col, probability)` of the highest-probability cell.
    pub fn highest_prob_cell(&self) -> (usize, usize, f64) {
        let (best_idx, &best_p) = self
            .probs
            .iter()
            .enumerate()
            .max_by(|(i, a), (j, b)| a.total_cmp(b).then(j.cmp(i)))
            .expect("grid is non-empty");
        (best_idx / self.cols, best_idx % self.cols, best_p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_validation_guards() {
        assert!(SarProbabilityMap::new(0, 3).is_err());
        assert!(SarProbabilityMap::new(3, 0).is_err());
        let mut map = SarProbabilityMap::new(2, 2).unwrap();
        let nan_sensor = SensorModel {
            p_detect: f64::NAN,
            p_false_alarm: 0.1,
        };
        assert!(map.update(0, 0, true, nan_sensor).is_err());
        let bad_sensor = SensorModel {
            p_detect: 1.2,
            p_false_alarm: 0.1,
        };
        assert!(map.update(0, 0, true, bad_sensor).is_err());
        let ok_sensor = SensorModel {
            p_detect: 0.9,
            p_false_alarm: 0.1,
        };
        assert!(map.update(2, 0, true, ok_sensor).is_err());
    }

    #[test]
    fn test_bayesian_update_and_highest_cell() {
        let mut map = SarProbabilityMap::new(2, 2).unwrap();
        let sensor = SensorModel {
            p_detect: 0.9,
            p_false_alarm: 0.1,
        };
        map.update(1, 0, true, sensor).unwrap();
        let (r, c, p) = map.highest_prob_cell();
        assert_eq!((r, c), (1, 0));
        assert!(p > 0.7);
        let sum: f64 = map.probabilities().iter().sum();
        assert!((sum - 1.0).abs() < 1e-9);

        map.update(1, 0, false, sensor).unwrap();
        let (_, _, p_after) = map.highest_prob_cell();
        assert!((p_after - 0.25).abs() < 1e-9);
    }

    #[test]
    fn test_uniform_grid_keeps_lowest_index() {
        let map = SarProbabilityMap::new(2, 2).unwrap();
        assert_eq!(map.highest_prob_cell(), (0, 0, 0.25));
    }
}
