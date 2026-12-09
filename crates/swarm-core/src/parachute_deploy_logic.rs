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

pub fn step_parachute_deploy(
    state: &mut ChuteDeployState,
    cfg: &ChuteDeployConfig,
    accel_mag_mps2: f64,
    tilt_rad: f64,
    agl_m: f64,
) -> Result<bool, ChuteDeployError> {
    validate_config(cfg)?;
    validate_telemetry(accel_mag_mps2, tilt_rad, agl_m)?;
    if state.deployed {
        return Ok(true);
    }
    if !state.armed {
        if agl_m >= cfg.min_agl_m + cfg.arm_hysteresis_m {
            state.armed = true;
        }
    } else if agl_m < cfg.min_agl_m {
        state.armed = false;
        state.fault_samples = 0;
        return Ok(false);
    }
    if state.armed {
        let in_fault = accel_mag_mps2 <= cfg.freefall_accel_max_mps2 || tilt_rad >= cfg.tumble_angle_rad;
        if in_fault {
            state.fault_samples = state.fault_samples.saturating_add(1);
            if state.fault_samples >= cfg.trigger_samples {
                state.deployed = true;
            }
        } else {
            state.fault_samples = 0;
        }
    }
    Ok(state.deployed)
}
