use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChuteDeployConfig {
    pub freefall_accel_max_mps2: f64,
    pub tumble_angle_rad: f64,
    pub min_agl_m: f64,
    pub arm_hysteresis_m: f64,
    pub trigger_samples: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChuteDeployError {
    InvalidConfig(&'static str),
    InvalidTelemetry(&'static str),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ChuteDeployState {
    pub armed: bool,
    pub deployed: bool,
    pub fault_samples: u32,
}

pub fn validate_config(cfg: &ChuteDeployConfig) -> Result<(), ChuteDeployError> {
    if !cfg.freefall_accel_max_mps2.is_finite() || cfg.freefall_accel_max_mps2 < 0.0 {
        return Err(ChuteDeployError::InvalidConfig("freefall_accel_max_mps2"));
    }
    if !cfg.tumble_angle_rad.is_finite() || cfg.tumble_angle_rad <= 0.0 || cfg.tumble_angle_rad > PI {
        return Err(ChuteDeployError::InvalidConfig("tumble_angle_rad"));
    }
    if !cfg.min_agl_m.is_finite() || cfg.min_agl_m < 0.0 {
        return Err(ChuteDeployError::InvalidConfig("min_agl_m"));
    }
    if !cfg.arm_hysteresis_m.is_finite() || cfg.arm_hysteresis_m < 0.0 {
        return Err(ChuteDeployError::InvalidConfig("arm_hysteresis_m"));
    }
    if cfg.trigger_samples == 0 {
        return Err(ChuteDeployError::InvalidConfig("trigger_samples"));
    }
    Ok(())
}

pub fn validate_telemetry(accel_mag_mps2: f64, tilt_rad: f64, agl_m: f64) -> Result<(), ChuteDeployError> {
    if !accel_mag_mps2.is_finite() || accel_mag_mps2 < 0.0 {
        return Err(ChuteDeployError::InvalidTelemetry("accel_mag_mps2"));
    }
    if !tilt_rad.is_finite() || tilt_rad < 0.0 {
        return Err(ChuteDeployError::InvalidTelemetry("tilt_rad"));
    }
    if !agl_m.is_finite() {
        return Err(ChuteDeployError::InvalidTelemetry("agl_m"));
    }
    Ok(())
}
