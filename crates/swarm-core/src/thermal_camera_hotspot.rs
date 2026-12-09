//! 2D IR thermal frame hotspot threshold detector and intensity-weighted centroid estimator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalHotspotConfig {
    pub threshold_c: f64,
}

impl Default for ThermalHotspotConfig {
    fn default() -> Self {
        Self { threshold_c: 50.0 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalHotspot {
    pub centroid_x: f64,
    pub centroid_y: f64,
    pub max_temp_c: f64,
    pub pixel_count: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalHotspotError {
    EmptyFrame,
    DimensionMismatch,
    NonFiniteValue,
}

pub fn validate_thermal_frame(
    frame: &[f64],
    width: usize,
    height: usize,
    threshold_c: f64,
) -> Result<(), ThermalHotspotError> {
    if !threshold_c.is_finite() {
        return Err(ThermalHotspotError::NonFiniteValue);
    }
    if width == 0 || height == 0 || frame.is_empty() {
        return Err(ThermalHotspotError::EmptyFrame);
    }
    if frame.len() != width.saturating_mul(height) {
        return Err(ThermalHotspotError::DimensionMismatch);
    }
    if frame.iter().any(|v| !v.is_finite()) {
        return Err(ThermalHotspotError::NonFiniteValue);
    }
    Ok(())
}
