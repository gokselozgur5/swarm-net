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
    if !cfg.tumble_angle_rad.is_finite() || cfg.tumble_angle_rad <= 0.0 || cfg.tumble_angle_rad > PI
    {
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

pub fn validate_telemetry(
    accel_mag_mps2: f64,
    tilt_rad: f64,
    agl_m: f64,
) -> Result<(), ChuteDeployError> {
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
        let in_fault =
            accel_mag_mps2 <= cfg.freefall_accel_max_mps2 || tilt_rad >= cfg.tumble_angle_rad;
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

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> ChuteDeployConfig {
        ChuteDeployConfig {
            freefall_accel_max_mps2: 2.5,
            tumble_angle_rad: 1.2,
            min_agl_m: 20.0,
            arm_hysteresis_m: 5.0,
            trigger_samples: 3,
        }
    }

    #[test]
    fn rejects_invalid_inputs() {
        let mut s = ChuteDeployState::default();
        let bad = ChuteDeployConfig {
            trigger_samples: 0,
            ..cfg()
        };
        assert_eq!(
            step_parachute_deploy(&mut s, &bad, 9.8, 0.1, 30.0),
            Err(ChuteDeployError::InvalidConfig("trigger_samples"))
        );
        assert_eq!(
            step_parachute_deploy(&mut s, &cfg(), f64::NAN, 0.1, 30.0),
            Err(ChuteDeployError::InvalidTelemetry("accel_mag_mps2"))
        );
        assert_eq!(
            step_parachute_deploy(&mut s, &cfg(), 9.8, 0.1, f64::INFINITY),
            Err(ChuteDeployError::InvalidTelemetry("agl_m"))
        );
    }

    #[test]
    fn arming_hysteresis_and_disarm() {
        let mut s = ChuteDeployState::default();
        assert_eq!(
            step_parachute_deploy(&mut s, &cfg(), 1.0, 0.0, 22.0),
            Ok(false)
        );
        assert!(!s.armed);
        assert_eq!(
            step_parachute_deploy(&mut s, &cfg(), 1.0, 0.0, 25.0),
            Ok(false)
        );
        assert!(s.armed);
        assert_eq!(s.fault_samples, 1);
        assert_eq!(
            step_parachute_deploy(&mut s, &cfg(), 1.0, 0.0, 19.0),
            Ok(false)
        );
        assert!(!s.armed);
        assert_eq!(s.fault_samples, 0);
    }

    #[test]
    fn persistence_and_deploy_latch() {
        let mut s = ChuteDeployState::default();
        let c = cfg();
        assert_eq!(step_parachute_deploy(&mut s, &c, 1.0, 0.0, 30.0), Ok(false));
        assert_eq!(step_parachute_deploy(&mut s, &c, 9.8, 0.1, 30.0), Ok(false));
        assert_eq!(s.fault_samples, 0);
        assert_eq!(step_parachute_deploy(&mut s, &c, 9.8, 1.3, 30.0), Ok(false));
        assert_eq!(step_parachute_deploy(&mut s, &c, 9.8, 1.3, 30.0), Ok(false));
        assert_eq!(step_parachute_deploy(&mut s, &c, 9.8, 1.3, 30.0), Ok(true));
        assert_eq!(step_parachute_deploy(&mut s, &c, 9.8, 0.0, 5.0), Ok(true));
    }
}
