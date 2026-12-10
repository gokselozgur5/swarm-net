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
}
