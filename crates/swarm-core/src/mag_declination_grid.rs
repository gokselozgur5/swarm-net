//! Bilinear lat/lon magnetic declination lookup grid and heading converter.

use std::fmt;

/// Errors returned when constructing or querying a declination grid.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MagDeclinationError {
    /// Grid has fewer than two rows or columns, or mismatched value length.
    InvalidDimensions,
    /// A coordinate, step, or declination value is NaN or infinite.
    NonFiniteValue,
    /// Latitude or longitude step is not strictly positive.
    NonPositiveStep,
    /// Query coordinate lies outside the grid bounds.
    OutOfBounds,
}

impl fmt::Display for MagDeclinationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDimensions => write!(f, "invalid grid dimensions"),
            Self::NonFiniteValue => write!(f, "non-finite floating-point value"),
            Self::NonPositiveStep => write!(f, "grid step must be positive"),
            Self::OutOfBounds => write!(f, "coordinate out of grid bounds"),
        }
    }
}

impl std::error::Error for MagDeclinationError {}

/// Uniformly spaced lat/lon grid of magnetic declination in degrees (east positive).
#[derive(Debug, Clone, PartialEq)]
pub struct MagDeclinationGrid {
    pub(crate) min_lat: f64,
    pub(crate) min_lon: f64,
    pub(crate) lat_step: f64,
    pub(crate) lon_step: f64,
    pub(crate) rows: usize,
    pub(crate) cols: usize,
    pub(crate) values: Vec<f64>,
}

impl MagDeclinationGrid {
    /// Creates a validated declination grid stored in row-major order (`rows * cols`).
    pub fn new(
        min_lat: f64,
        min_lon: f64,
        lat_step: f64,
        lon_step: f64,
        rows: usize,
        cols: usize,
        values: Vec<f64>,
    ) -> Result<Self, MagDeclinationError> {
        if rows < 2 || cols < 2 || values.len() != rows.saturating_mul(cols) {
            return Err(MagDeclinationError::InvalidDimensions);
        }
        if ![min_lat, min_lon, lat_step, lon_step]
            .iter()
            .all(|v| v.is_finite())
            || !values.iter().all(|v| v.is_finite())
        {
            return Err(MagDeclinationError::NonFiniteValue);
        }
        if lat_step <= 0.0 || lon_step <= 0.0 {
            return Err(MagDeclinationError::NonPositiveStep);
        }
        Ok(Self {
            min_lat,
            min_lon,
            lat_step,
            lon_step,
            rows,
            cols,
            values,
        })
    }

    /// Bilinearly interpolates magnetic declination (degrees) at `(lat, lon)`.
    pub fn lookup(&self, lat: f64, lon: f64) -> Result<f64, MagDeclinationError> {
        if !lat.is_finite() || !lon.is_finite() {
            return Err(MagDeclinationError::NonFiniteValue);
        }
        let max_lat = self.min_lat + self.lat_step * (self.rows - 1) as f64;
        let max_lon = self.min_lon + self.lon_step * (self.cols - 1) as f64;
        if lat < self.min_lat || lat > max_lat || lon < self.min_lon || lon > max_lon {
            return Err(MagDeclinationError::OutOfBounds);
        }
        let fy = (lat - self.min_lat) / self.lat_step;
        let fx = (lon - self.min_lon) / self.lon_step;
        let r0 = (fy.floor() as usize).min(self.rows - 2);
        let c0 = (fx.floor() as usize).min(self.cols - 2);
        let ty = fy - r0 as f64;
        let tx = fx - c0 as f64;
        let v00 = self.values[r0 * self.cols + c0];
        let v01 = self.values[r0 * self.cols + c0 + 1];
        let v10 = self.values[(r0 + 1) * self.cols + c0];
        let v11 = self.values[(r0 + 1) * self.cols + c0 + 1];
        let top = v00 + tx * (v01 - v00);
        let bot = v10 + tx * (v11 - v10);
        Ok(top + ty * (bot - top))
    }

    /// Converts magnetic heading (deg) to true heading wrapped to `[0, 360)`.
    pub fn magnetic_to_true(
        &self,
        lat: f64,
        lon: f64,
        mag_deg: f64,
    ) -> Result<f64, MagDeclinationError> {
        if !mag_deg.is_finite() {
            return Err(MagDeclinationError::NonFiniteValue);
        }
        Ok(wrap_heading_deg(mag_deg + self.lookup(lat, lon)?))
    }

    /// Converts true heading (deg) to magnetic heading wrapped to `[0, 360)`.
    pub fn true_to_magnetic(
        &self,
        lat: f64,
        lon: f64,
        true_deg: f64,
    ) -> Result<f64, MagDeclinationError> {
        if !true_deg.is_finite() {
            return Err(MagDeclinationError::NonFiniteValue);
        }
        Ok(wrap_heading_deg(true_deg - self.lookup(lat, lon)?))
    }
}

/// Wraps an angle in degrees into `[0.0, 360.0)`.
pub fn wrap_heading_deg(deg: f64) -> f64 {
    let wrapped = deg.rem_euclid(360.0);
    if wrapped >= 360.0 {
        0.0
    } else {
        wrapped
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_grid() -> MagDeclinationGrid {
        MagDeclinationGrid::new(40.0, 28.0, 1.0, 1.0, 2, 2, vec![4.0, 6.0, 8.0, 10.0]).unwrap()
    }

    #[test]
    fn bilinear_interpolation_exact_and_midpoint() {
        let g = sample_grid();
        assert!((g.lookup(40.0, 28.0).unwrap() - 4.0).abs() < 1e-12);
        assert!((g.lookup(41.0, 29.0).unwrap() - 10.0).abs() < 1e-12);
        assert!((g.lookup(40.5, 28.5).unwrap() - 7.0).abs() < 1e-12);
    }

    #[test]
    fn heading_conversion_wraps_across_zero() {
        let g = sample_grid();
        assert!((g.magnetic_to_true(40.5, 28.5, 356.0).unwrap() - 3.0).abs() < 1e-12);
        assert!((g.true_to_magnetic(40.5, 28.5, 3.0).unwrap() - 356.0).abs() < 1e-12);
    }

    #[test]
    fn rejects_invalid_inputs_and_out_of_bounds() {
        assert_eq!(
            MagDeclinationGrid::new(0.0, 0.0, 1.0, 1.0, 1, 2, vec![1.0, 2.0]),
            Err(MagDeclinationError::InvalidDimensions)
        );
        assert_eq!(
            MagDeclinationGrid::new(0.0, 0.0, 0.0, 1.0, 2, 2, vec![1.0; 4]),
            Err(MagDeclinationError::NonPositiveStep)
        );
        let g = sample_grid();
        assert_eq!(g.lookup(39.9, 28.5), Err(MagDeclinationError::OutOfBounds));
        assert_eq!(
            g.lookup(f64::NAN, 28.5),
            Err(MagDeclinationError::NonFiniteValue)
        );
    }
}
