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
}
