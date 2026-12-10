//! Piecewise-linear temperature-indexed sensor zero-bias calibration table.

/// Single temperature-to-bias calibration knot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalDriftPoint {
    /// Sensor temperature in degrees Celsius.
    pub temp_c: f64,
    /// Measured zero-bias offset at `temp_c`.
    pub bias: f64,
}

/// Validation errors for [`ThermalDriftTable`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalDriftError {
    /// Fewer than two calibration knots were supplied.
    TooFewPoints,
    /// A temperature, bias, or query value is NaN or infinite.
    NonFiniteInput,
    /// Calibration temperatures are not strictly increasing.
    NonIncreasingTemperature,
}

/// Piecewise-linear temperature-indexed zero-bias table.
#[derive(Debug, Clone, PartialEq)]
pub struct ThermalDriftTable {
    points: Vec<ThermalDriftPoint>,
}

impl ThermalDriftTable {
    /// Builds a validated calibration table from strictly increasing temperatures.
    pub fn new(points: Vec<ThermalDriftPoint>) -> Result<Self, ThermalDriftError> {
        if points.len() < 2 {
            return Err(ThermalDriftError::TooFewPoints);
        }
        for (idx, pt) in points.iter().enumerate() {
            if !pt.temp_c.is_finite() || !pt.bias.is_finite() {
                return Err(ThermalDriftError::NonFiniteInput);
            }
            if idx > 0 && pt.temp_c <= points[idx - 1].temp_c {
                return Err(ThermalDriftError::NonIncreasingTemperature);
            }
        }
        Ok(Self { points })
    }

    /// Looks up the interpolated zero-bias at `temp_c`, clamping out-of-range inputs.
    pub fn bias_at(&self, temp_c: f64) -> Result<f64, ThermalDriftError> {
        if !temp_c.is_finite() {
            return Err(ThermalDriftError::NonFiniteInput);
        }
        let first = self.points[0];
        if temp_c <= first.temp_c {
            return Ok(first.bias);
        }
        let last = self.points[self.points.len() - 1];
        if temp_c >= last.temp_c {
            return Ok(last.bias);
        }
        let upper = self.points.partition_point(|p| p.temp_c <= temp_c);
        let lo = self.points[upper - 1];
        let hi = self.points[upper];
        let t = (temp_c - lo.temp_c) / (hi.temp_c - lo.temp_c);
        Ok(lo.bias + t * (hi.bias - lo.bias))
    }

    /// Subtracts the temperature-indexed zero-bias from a raw sensor reading.
    pub fn correct(&self, raw: f64, temp_c: f64) -> Result<f64, ThermalDriftError> {
        if !raw.is_finite() {
            return Err(ThermalDriftError::NonFiniteInput);
        }
        Ok(raw - self.bias_at(temp_c)?)
    }

    /// Returns the maximum absolute residual bias across verification `samples`.
    pub fn max_residual(&self, samples: &[ThermalDriftPoint]) -> Result<f64, ThermalDriftError> {
        let mut max_err = 0.0_f64;
        for sample in samples {
            if !sample.bias.is_finite() {
                return Err(ThermalDriftError::NonFiniteInput);
            }
            let err = (sample.bias - self.bias_at(sample.temp_c)?).abs();
            if err > max_err {
                max_err = err;
            }
        }
        Ok(max_err)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_table() -> ThermalDriftTable {
        ThermalDriftTable::new(vec![
            ThermalDriftPoint {
                temp_c: -10.0,
                bias: -0.2,
            },
            ThermalDriftPoint {
                temp_c: 10.0,
                bias: 0.2,
            },
            ThermalDriftPoint {
                temp_c: 30.0,
                bias: 1.0,
            },
        ])
        .unwrap()
    }

    #[test]
    fn rejects_invalid_tables() {
        assert_eq!(
            ThermalDriftTable::new(vec![]).unwrap_err(),
            ThermalDriftError::TooFewPoints
        );
        assert_eq!(
            ThermalDriftTable::new(vec![
                ThermalDriftPoint {
                    temp_c: 10.0,
                    bias: 0.1
                },
                ThermalDriftPoint {
                    temp_c: 10.0,
                    bias: 0.2
                },
            ])
            .unwrap_err(),
            ThermalDriftError::NonIncreasingTemperature
        );
        assert_eq!(
            ThermalDriftTable::new(vec![
                ThermalDriftPoint {
                    temp_c: f64::NAN,
                    bias: 0.0
                },
                ThermalDriftPoint {
                    temp_c: 20.0,
                    bias: 0.1
                },
            ])
            .unwrap_err(),
            ThermalDriftError::NonFiniteInput
        );
    }

    #[test]
    fn interpolates_clamps_corrects_and_checks_residual() {
        let tbl = sample_table();
        assert!((tbl.bias_at(-25.0).unwrap() - (-0.2)).abs() < 1e-9);
        assert!((tbl.bias_at(0.0).unwrap() - 0.0).abs() < 1e-9);
        assert!((tbl.bias_at(20.0).unwrap() - 0.6).abs() < 1e-9);
        assert!((tbl.bias_at(50.0).unwrap() - 1.0).abs() < 1e-9);
        assert!((tbl.correct(10.6, 20.0).unwrap() - 10.0).abs() < 1e-9);
        let res = tbl
            .max_residual(&[ThermalDriftPoint {
                temp_c: 20.0,
                bias: 0.65,
            }])
            .unwrap();
        assert!((res - 0.05).abs() < 1e-9);
    }
}
