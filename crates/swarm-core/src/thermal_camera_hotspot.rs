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

pub fn detect_hotspot(
    frame: &[f64],
    width: usize,
    height: usize,
    config: ThermalHotspotConfig,
) -> Result<Option<ThermalHotspot>, ThermalHotspotError> {
    validate_thermal_frame(frame, width, height, config.threshold_c)?;
    let mut sum_w = 0.0_f64;
    let mut sum_x = 0.0_f64;
    let mut sum_y = 0.0_f64;
    let mut max_temp = f64::NEG_INFINITY;
    let mut count = 0_usize;

    for (idx, &temp) in frame.iter().enumerate() {
        if temp >= config.threshold_c {
            let weight = (temp - config.threshold_c).max(1e-9);
            let x = (idx % width) as f64;
            let y = (idx / width) as f64;
            sum_w += weight;
            sum_x += x * weight;
            sum_y += y * weight;
            if temp > max_temp {
                max_temp = temp;
            }
            count += 1;
        }
    }

    if count == 0 {
        return Ok(None);
    }

    Ok(Some(ThermalHotspot {
        centroid_x: sum_x / sum_w,
        centroid_y: sum_y / sum_w,
        max_temp_c: max_temp,
        pixel_count: count,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_frames() {
        let cfg = ThermalHotspotConfig::default();
        assert_eq!(
            detect_hotspot(&[], 0, 0, cfg),
            Err(ThermalHotspotError::EmptyFrame)
        );
        assert_eq!(
            detect_hotspot(&[20.0, 30.0], 2, 2, cfg),
            Err(ThermalHotspotError::DimensionMismatch)
        );
        assert_eq!(
            detect_hotspot(&[20.0, f64::NAN], 2, 1, cfg),
            Err(ThermalHotspotError::NonFiniteValue)
        );
    }

    #[test]
    fn returns_none_below_threshold() {
        let frame = [20.0, 30.0, 40.0, 49.9];
        let res = detect_hotspot(&frame, 2, 2, ThermalHotspotConfig::default()).unwrap();
        assert_eq!(res, None);
    }

    #[test]
    fn computes_weighted_centroid() {
        let frame = [20.0, 60.0, 20.0, 70.0];
        let cfg = ThermalHotspotConfig { threshold_c: 50.0 };
        let spot = detect_hotspot(&frame, 2, 2, cfg).unwrap().unwrap();
        assert_eq!(spot.pixel_count, 2);
        assert_eq!(spot.max_temp_c, 70.0);
        assert!((spot.centroid_x - 1.0).abs() < 1e-9);
        assert!((spot.centroid_y - (20.0 / 30.0)).abs() < 1e-9);
    }
}
