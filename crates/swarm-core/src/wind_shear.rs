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

/// Compute 3D wind shear magnitude (1/s) along the separation between two samples.
pub fn compute_total_shear(a: &WindSample, b: &WindSample, config: &ShearConfig) -> f64 {
    let delta = b.position_m.sub(a.position_m);
    let dz = delta.z.abs();
    let dxy = (delta.x * delta.x + delta.y * delta.y).sqrt();
    if dz < config.min_altitude_delta_m && dxy < config.min_horizontal_delta_m {
        return 0.0;
    }
    let dist = delta.norm();
    if dist == 0.0 {
        return 0.0;
    }
    b.wind_mps.sub(a.wind_mps).norm() / dist
}

/// Estimate gust statistics. Unusable measurements produce NaN in all four fields.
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
        let p = s.position_m;
        if !sum.is_finite()
            || !p.x.is_finite()
            || !p.y.is_finite()
            || !p.z.is_finite()
            || !s.timestamp_s.is_finite()
        {
            return GustEstimate {
                mean_speed_mps: f64::NAN,
                peak_speed_mps: f64::NAN,
                gust_spread_mps: f64::NAN,
                gust_factor: f64::NAN,
            };
        }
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

/// Classify flight safety alert level from shear magnitude (1/s) and gust spread (m/s).
pub fn classify_alert(shear_s: f64, gust_spread_mps: f64, config: &ShearConfig) -> WindShearAlert {
    if !shear_s.is_finite() || !gust_spread_mps.is_finite() {
        return WindShearAlert::Critical;
    }
    if shear_s >= config.critical_shear_s || gust_spread_mps >= config.critical_gust_mps {
        WindShearAlert::Critical
    } else if shear_s >= config.warning_shear_s || gust_spread_mps >= config.warning_gust_mps {
        WindShearAlert::Warning
    } else if shear_s >= config.advisory_shear_s || gust_spread_mps >= config.advisory_gust_mps {
        WindShearAlert::Advisory
    } else {
        WindShearAlert::Nominal
    }
}

/// Evaluate a slice of recent wind samples and return the highest shear alert level.
pub fn evaluate_wind_shear(samples: &[WindSample], config: &ShearConfig) -> WindShearAlert {
    let gust = estimate_gust(samples);
    let mut max_shear = 0.0_f64;
    for pair in samples.windows(2) {
        let s = compute_total_shear(&pair[0], &pair[1], config);
        if !s.is_finite() {
            return WindShearAlert::Critical;
        }
        if s > max_shear {
            max_shear = s;
        }
    }
    classify_alert(max_shear, gust.gust_spread_mps, config)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(x: f64, y: f64, z: f64, wx: f64, wy: f64, wz: f64) -> WindSample {
        WindSample {
            position_m: Vec3::new(x, y, z),
            wind_mps: Vec3::new(wx, wy, wz),
            timestamp_s: 0.0,
        }
    }

    #[test]
    fn invalid_samples_cannot_clear_a_weather_alert() {
        let cfg = ShearConfig::default();
        let calm = sample(0., 0., 50., 0., 0., 0.);
        let gust = sample(0., 0., 50., 30., 0., 0.);
        let mut invalid = calm;
        invalid.wind_mps.x = f64::NAN;
        for samples in [[invalid, calm, gust, calm], [calm, gust, calm, invalid]] {
            assert!(estimate_gust(&samples).gust_spread_mps.is_nan());
            assert_eq!(
                evaluate_wind_shear(&samples, &cfg),
                WindShearAlert::Critical
            );
        }
        invalid = calm;
        invalid.position_m.z = f64::INFINITY;
        assert_eq!(
            evaluate_wind_shear(&[calm, invalid], &cfg),
            WindShearAlert::Critical
        );
        assert_eq!(classify_alert(f64::NAN, 0., &cfg), WindShearAlert::Critical);
    }

    #[test]
    fn vertical_and_horizontal_shear_gradients() {
        let a = sample(0.0, 0.0, 10.0, 2.0, 0.0, 0.0);
        let b = sample(0.0, 0.0, 30.0, 6.0, 0.0, 0.0);
        assert!((compute_vertical_shear(&a, &b, 1.0) - 0.2).abs() < 1e-6);
        assert_eq!(compute_horizontal_shear(&a, &b, 1.0), 0.0);
    }

    #[test]
    fn gust_detector_and_alert_classification() {
        let cfg = ShearConfig::default();
        let samples = [
            sample(0.0, 0.0, 10.0, 4.0, 0.0, 0.0),
            sample(0.0, 0.0, 20.0, 18.0, 0.0, 0.0),
        ];
        let gust = estimate_gust(&samples);
        assert!((gust.mean_speed_mps - 11.0).abs() < 1e-6);
        assert!((gust.gust_spread_mps - 7.0).abs() < 1e-6);
        assert_eq!(
            evaluate_wind_shear(&samples, &cfg),
            WindShearAlert::Critical
        );
    }

    #[test]
    fn total_shear_uses_single_3d_gradient_without_axis_double_counting() {
        let cfg = ShearConfig::default();

        // Cruise pair: 15 m across, 1.2 m up, dv = 0.4 m/s -> gradient ~0.0266 (Nominal).
        let a = sample(0.0, 0.0, 50.0, 5.0, 0.0, 0.0);
        let b_high = sample(15.0, 0.0, 51.2, 5.4, 0.0, 0.0);
        let b_low = sample(15.0, 0.0, 50.9, 5.4, 0.0, 0.0);
        assert!((compute_total_shear(&a, &b_high, &cfg) - 0.4 / 226.44_f64.sqrt()).abs() < 1e-6);
        assert_eq!(
            evaluate_wind_shear(&[a, b_high], &cfg),
            WindShearAlert::Nominal
        );
        assert_eq!(
            evaluate_wind_shear(&[a, b_low], &cfg),
            WindShearAlert::Nominal
        );

        // Diagonal pair: 5 m up, 5 m across, dv = 1.0 m/s -> gradient ~0.1414 (Advisory).
        let d1 = sample(0.0, 0.0, 50.0, 5.0, 0.0, 0.0);
        let d2 = sample(5.0, 0.0, 55.0, 6.0, 0.0, 0.0);
        assert!((compute_total_shear(&d1, &d2, &cfg) - 1.0 / 50.0_f64.sqrt()).abs() < 1e-6);
        assert_eq!(
            evaluate_wind_shear(&[d1, d2], &cfg),
            WindShearAlert::Advisory
        );

        // Near-vertical pair: 1 cm horizontal change across 1.0 m threshold must not jump alerts.
        let v_a = sample(0.0, 0.0, 50.0, 5.0, 0.0, 0.0);
        let v_b1 = sample(0.99, 0.0, 60.0, 6.0, 0.0, 0.0);
        let v_b2 = sample(1.00, 0.0, 60.0, 6.0, 0.0, 0.0);
        assert_eq!(
            evaluate_wind_shear(&[v_a, v_b1], &cfg),
            WindShearAlert::Advisory
        );
        assert_eq!(
            evaluate_wind_shear(&[v_a, v_b2], &cfg),
            WindShearAlert::Advisory
        );
        assert!(
            (compute_total_shear(&v_a, &v_b1, &cfg) - compute_total_shear(&v_a, &v_b2, &cfg)).abs()
                < 1e-3
        );
    }
}
