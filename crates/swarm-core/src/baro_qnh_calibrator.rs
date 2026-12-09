//! Barometric altimeter QNH calibrator and slow GPS-altitude drift bias estimator.

/// Configuration for QNH calibration and GPS-altitude bias tracking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroQnhConfig {
    /// Standard sea-level pressure in Pascals (default 101325.0 Pa).
    pub std_sea_level_pa: f64,
    /// EMA smoothing factor for slow GPS-altitude bias updates in (0, 1].
    pub bias_alpha: f64,
    /// Maximum absolute bias clamp in meters.
    pub max_bias_m: f64,
}

impl Default for BaroQnhConfig {
    fn default() -> Self {
        Self {
            std_sea_level_pa: 101_325.0,
            bias_alpha: 0.05,
            max_bias_m: 150.0,
        }
    }
}

/// Stateful QNH pressure calibrator and GPS-altitude drift bias tracker.
#[derive(Debug, Clone)]
pub struct BaroQnhCalibrator {
    pub(crate) config: BaroQnhConfig,
    pub(crate) qnh_pa: f64,
    pub(crate) gps_bias_m: f64,
}

impl BaroQnhCalibrator {
    /// Create a new calibrator with the given configuration.
    pub fn new(config: BaroQnhConfig) -> Self {
        let std_pa = if config.std_sea_level_pa.is_finite() && config.std_sea_level_pa > 0.0 {
            config.std_sea_level_pa
        } else {
            101_325.0
        };
        let alpha = if config.bias_alpha.is_finite() && config.bias_alpha > 0.0 {
            config.bias_alpha.min(1.0)
        } else {
            0.05
        };
        let max_bias = if config.max_bias_m.is_finite() && config.max_bias_m >= 0.0 {
            config.max_bias_m
        } else {
            150.0
        };
        Self {
            config: BaroQnhConfig {
                std_sea_level_pa: std_pa,
                bias_alpha: alpha,
                max_bias_m: max_bias,
            },
            qnh_pa: std_pa,
            gps_bias_m: 0.0,
        }
    }

    pub(crate) fn valid_pressure(pressure_pa: f64) -> Option<f64> {
        if pressure_pa.is_finite() && pressure_pa > 0.0 {
            Some(pressure_pa)
        } else {
            None
        }
    }

    /// Return current QNH sea-level pressure in Pascals.
    pub fn qnh_pa(&self) -> f64 {
        self.qnh_pa
    }

    /// Return current estimated GPS-altitude bias in meters.
    pub fn gps_bias_m(&self) -> f64 {
        self.gps_bias_m
    }

    /// Convert static pressure to altitude in meters using a reference sea-level pressure.
    pub fn altitude_from_pressure(pressure_pa: f64, ref_pa: f64) -> Option<f64> {
        let p = Self::valid_pressure(pressure_pa)?;
        let r = Self::valid_pressure(ref_pa)?;
        Some(44_330.77 * (1.0 - (p / r).powf(0.190_263_236_5)))
    }

    /// Calibrate QNH sea-level pressure from static pressure and known reference altitude.
    pub fn calibrate_qnh(&mut self, pressure_pa: f64, ref_alt_m: f64) -> Option<f64> {
        let p = Self::valid_pressure(pressure_pa)?;
        if !ref_alt_m.is_finite() {
            return None;
        }
        let base = 1.0 - 2.255_77e-5 * ref_alt_m;
        if base <= 0.0 {
            return None;
        }
        let qnh = p / base.powf(5.255_88);
        if qnh.is_finite() && qnh > 0.0 {
            self.qnh_pa = qnh;
            Some(qnh)
        } else {
            None
        }
    }

    /// Update slow GPS-altitude drift bias using EMA against QNH-calibrated baro altitude.
    pub fn update_gps_bias(&mut self, pressure_pa: f64, gps_alt_m: f64) -> Option<f64> {
        if !gps_alt_m.is_finite() {
            return None;
        }
        let baro_alt = Self::altitude_from_pressure(pressure_pa, self.qnh_pa)?;
        let residual = gps_alt_m - baro_alt;
        let alpha = self.config.bias_alpha;
        let next = (1.0 - alpha) * self.gps_bias_m + alpha * residual;
        self.gps_bias_m = next.clamp(-self.config.max_bias_m, self.config.max_bias_m);
        Some(self.gps_bias_m)
    }

    /// Compute QNH- and bias-corrected altitude in meters.
    pub fn corrected_altitude(&self, pressure_pa: f64) -> Option<f64> {
        let baro_alt = Self::altitude_from_pressure(pressure_pa, self.qnh_pa)?;
        Some(baro_alt + self.gps_bias_m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn qnh_calibration_and_roundtrip() {
        let mut cal = BaroQnhCalibrator::new(BaroQnhConfig::default());
        let qnh = cal.calibrate_qnh(95_461.0, 500.0).unwrap();
        assert!((qnh - 101_325.0).abs() < 15.0);
        let alt = cal.corrected_altitude(95_461.0).unwrap();
        assert!((alt - 500.0).abs() < 0.5);
    }

    #[test]
    fn gps_bias_ema_and_clamp() {
        let mut cal = BaroQnhCalibrator::new(BaroQnhConfig {
            std_sea_level_pa: 101_325.0,
            bias_alpha: 0.5,
            max_bias_m: 10.0,
        });
        let b1 = cal.update_gps_bias(101_325.0, 4.0).unwrap();
        assert!((b1 - 2.0).abs() < 1e-6);
        let b2 = cal.update_gps_bias(101_325.0, 50.0).unwrap();
        assert!((b2 - 10.0).abs() < 1e-6);
    }

    #[test]
    fn guards_reject_invalid_inputs() {
        let mut cal = BaroQnhCalibrator::new(BaroQnhConfig::default());
        assert!(cal.calibrate_qnh(0.0, 100.0).is_none());
        assert!(cal.calibrate_qnh(-100.0, 100.0).is_none());
        assert!(cal.calibrate_qnh(f64::NAN, 100.0).is_none());
        assert!(cal.calibrate_qnh(101_325.0, f64::INFINITY).is_none());
        assert!(cal.update_gps_bias(101_325.0, f64::NAN).is_none());
        assert!(cal.corrected_altitude(-1.0).is_none());
    }
}
