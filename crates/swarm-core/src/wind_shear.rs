//! 3D wind shear and gust alert estimation for UAV flight safety.

use crate::vec3::Vec3;

/// Wind measurement sample at a 3D position and timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindSample {
    pub position_m: Vec3,
    pub wind_mps: Vec3,
    pub timestamp_s: f64,
}

/// Threshold configuration for wind shear and gust alerting.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShearConfig {
    pub advisory_shear_s: f64,
    pub warning_shear_s: f64,
    pub critical_shear_s: f64,
    pub advisory_gust_mps: f64,
    pub warning_gust_mps: f64,
    pub critical_gust_mps: f64,
    pub min_altitude_delta_m: f64,
    pub min_horizontal_delta_m: f64,
}

impl Default for ShearConfig {
    fn default() -> Self {
        Self {
            advisory_shear_s: 0.08,
            warning_shear_s: 0.15,
            critical_shear_s: 0.25,
            advisory_gust_mps: 4.0,
            warning_gust_mps: 8.0,
            critical_gust_mps: 12.0,
            min_altitude_delta_m: 1.0,
            min_horizontal_delta_m: 1.0,
        }
    }
}

/// Gust statistics derived from a sliding window of wind samples.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GustEstimate {
    pub mean_speed_mps: f64,
    pub peak_speed_mps: f64,
    pub gust_spread_mps: f64,
    pub gust_factor: f64,
}

/// Flight safety alert level for wind shear and gust conditions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum WindShearAlert {
    Nominal,
    Advisory,
    Warning,
    Critical,
}

/// Compute vertical wind shear magnitude (1/s) between two 3D wind samples.
pub fn compute_vertical_shear(a: &WindSample, b: &WindSample, min_dz_m: f64) -> f64 {
    let dz = (b.position_m.z - a.position_m.z).abs();
    if dz < min_dz_m {
        return 0.0;
    }
    let dv = b.wind_mps.sub(a.wind_mps).norm();
    dv / dz
}

/// Compute horizontal wind shear magnitude (1/s) between two 3D wind samples.
pub fn compute_horizontal_shear(a: &WindSample, b: &WindSample, min_dxy_m: f64) -> f64 {
    let dx = b.position_m.x - a.position_m.x;
    let dy = b.position_m.y - a.position_m.y;
    let dxy = (dx * dx + dy * dy).sqrt();
    if dxy < min_dxy_m {
        return 0.0;
    }
    let dv = b.wind_mps.sub(a.wind_mps).norm();
    dv / dxy
}

/// Compute combined 3D wind shear magnitude (1/s) from vertical and horizontal gradients.
pub fn compute_total_shear(a: &WindSample, b: &WindSample, config: &ShearConfig) -> f64 {
    let vs = compute_vertical_shear(a, b, config.min_altitude_delta_m);
    let hs = compute_horizontal_shear(a, b, config.min_horizontal_delta_m);
    (vs * vs + hs * hs).sqrt()
}

/// Estimate wind gust statistics from a slice of wind samples.
pub fn estimate_gust(samples: &[WindSample]) -> GustEstimate {
    if samples.is_empty() {
        return GustEstimate {
            mean_speed_mps: 0.0,
            peak_speed_mps: 0.0,
            gust_spread_mps: 0.0,
            gust_factor: 1.0,
        };
    }
    let mut sum = 0.0;
    let mut peak = 0.0_f64;
    for s in samples {
        let speed = s.wind_mps.norm();
        sum += speed;
        if speed > peak {
            peak = speed;
        }
    }
    let mean = sum / samples.len() as f64;
    let spread = (peak - mean).max(0.0);
    let factor = if mean > 1e-6 { peak / mean } else { 1.0 };
    GustEstimate {
        mean_speed_mps: mean,
        peak_speed_mps: peak,
        gust_spread_mps: spread,
        gust_factor: factor,
    }
}
