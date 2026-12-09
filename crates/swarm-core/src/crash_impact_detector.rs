#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrashConfig {
    pub accel_jerk_threshold_g_s: f64,
    pub gyro_sat_rad_s: f64,
    pub inversion_cos_threshold: f64,
    pub inversion_hold_s: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrashReason {
    None,
    HighGJerk,
    GyroSaturation,
    SustainedInversion,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrashError {
    InvalidConfig,
    InvalidInput,
}

#[derive(Debug, Clone)]
pub struct CrashImpactDetector {
    config: CrashConfig,
    prev_accel_g: Option<[f64; 3]>,
    inversion_elapsed_s: f64,
    disarm_latched: bool,
    reason: CrashReason,
}

impl CrashImpactDetector {
    pub fn new(config: CrashConfig) -> Result<Self, CrashError> {
        let valid_pos = |v: f64| v.is_finite() && v > 0.0;
        let valid_cos = config.inversion_cos_threshold.is_finite()
            && (-1.0..=1.0).contains(&config.inversion_cos_threshold);
        if !valid_pos(config.accel_jerk_threshold_g_s)
            || !valid_pos(config.gyro_sat_rad_s)
            || !valid_pos(config.inversion_hold_s)
            || !valid_cos
        {
            return Err(CrashError::InvalidConfig);
        }
        Ok(Self {
            config,
            prev_accel_g: None,
            inversion_elapsed_s: 0.0,
            disarm_latched: false,
            reason: CrashReason::None,
        })
    }
}
