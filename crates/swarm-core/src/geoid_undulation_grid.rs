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

impl GeoidUndulationGrid {
    pub fn undulation_m(&self, lat_deg: f64, lon_deg: f64) -> Result<f64, GeoidGridError> {
        if !lat_deg.is_finite() || !lon_deg.is_finite() {
            return Err(GeoidGridError::NonFiniteValue);
        }
        let lat_max = self.lat_min_deg + self.step_deg * (self.rows - 1) as f64;
        let lon_max = self.lon_min_deg + self.step_deg * (self.cols - 1) as f64;
        if lat_deg < self.lat_min_deg || lat_deg > lat_max || lon_deg < self.lon_min_deg || lon_deg > lon_max {
            return Err(GeoidGridError::OutOfBounds);
        }
        let fy = (lat_deg - self.lat_min_deg) / self.step_deg;
        let fx = (lon_deg - self.lon_min_deg) / self.step_deg;
        let r0 = (fy.floor() as usize).min(self.rows - 2);
        let c0 = (fx.floor() as usize).min(self.cols - 2);
        let ty = fy - r0 as f64;
        let tx = fx - c0 as f64;
        let idx = |r: usize, c: usize| self.values_m[r * self.cols + c];
        let v0 = idx(r0, c0) * (1.0 - tx) + idx(r0, c0 + 1) * tx;
        let v1 = idx(r0 + 1, c0) * (1.0 - tx) + idx(r0 + 1, c0 + 1) * tx;
        Ok(v0 * (1.0 - ty) + v1 * ty)
    }

    pub fn hae_to_msl_m(&self, lat_deg: f64, lon_deg: f64, hae_m: f64) -> Result<f64, GeoidGridError> {
        if !hae_m.is_finite() {
            return Err(GeoidGridError::NonFiniteValue);
        }
        Ok(hae_m - self.undulation_m(lat_deg, lon_deg)?)
    }

    pub fn msl_to_hae_m(&self, lat_deg: f64, lon_deg: f64, msl_m: f64) -> Result<f64, GeoidGridError> {
        if !msl_m.is_finite() {
            return Err(GeoidGridError::NonFiniteValue);
        }
        Ok(msl_m + self.undulation_m(lat_deg, lon_deg)?)
    }
}
