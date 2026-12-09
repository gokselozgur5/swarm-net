#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeoidGridError {
    InvalidDimensions,
    InvalidStep,
    NonFiniteValue,
    OutOfBounds,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GeoidUndulationGrid {
    pub lat_min_deg: f64,
    pub lon_min_deg: f64,
    pub step_deg: f64,
    pub rows: usize,
    pub cols: usize,
    pub values_m: Vec<f64>,
}

impl GeoidUndulationGrid {
    pub fn new(
        lat_min_deg: f64,
        lon_min_deg: f64,
        step_deg: f64,
        rows: usize,
        cols: usize,
        values_m: Vec<f64>,
    ) -> Result<Self, GeoidGridError> {
        if rows < 2 || cols < 2 || values_m.len() != rows * cols {
            return Err(GeoidGridError::InvalidDimensions);
        }
        if !step_deg.is_finite() || step_deg <= 0.0 {
            return Err(GeoidGridError::InvalidStep);
        }
        if !lat_min_deg.is_finite()
            || !lon_min_deg.is_finite()
            || values_m.iter().any(|v| !v.is_finite())
        {
            return Err(GeoidGridError::NonFiniteValue);
        }
        let lat_max = lat_min_deg + step_deg * (rows - 1) as f64;
        let lon_max = lon_min_deg + step_deg * (cols - 1) as f64;
        if lat_min_deg < -90.0 || lat_max > 90.0 || lon_min_deg < -180.0 || lon_max > 180.0 {
            return Err(GeoidGridError::OutOfBounds);
        }
        Ok(Self {
            lat_min_deg,
            lon_min_deg,
            step_deg,
            rows,
            cols,
            values_m,
        })
    }
}
