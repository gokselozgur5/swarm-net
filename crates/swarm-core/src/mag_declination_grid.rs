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
}
