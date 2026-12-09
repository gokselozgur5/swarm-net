#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrearmConfig {
    pub min_battery_v: f64,
    pub min_gps_fix_type: u8,
    pub max_hdop: f64,
    pub max_rc_throttle: f64,
    pub max_tilt_deg: f64,
}

impl Default for PrearmConfig {
    fn default() -> Self {
        Self {
            min_battery_v: 14.0,
            min_gps_fix_type: 3,
            max_hdop: 2.0,
            max_rc_throttle: 0.05,
            max_tilt_deg: 15.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrearmTelemetry {
    pub battery_v: f64,
    pub gps_fix_type: u8,
    pub hdop: f64,
    pub imu_calibrated: bool,
    pub rc_throttle: f64,
    pub tilt_deg: f64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PrearmError {
    InvalidConfig(&'static str),
}

impl PrearmConfig {
    pub fn validate(&self) -> Result<(), PrearmError> {
        if !self.min_battery_v.is_finite() || self.min_battery_v <= 0.0 {
            return Err(PrearmError::InvalidConfig("min_battery_v"));
        }
        if !self.max_hdop.is_finite() || self.max_hdop <= 0.0 {
            return Err(PrearmError::InvalidConfig("max_hdop"));
        }
        if !self.max_rc_throttle.is_finite() || !(0.0..=1.0).contains(&self.max_rc_throttle) {
            return Err(PrearmError::InvalidConfig("max_rc_throttle"));
        }
        if !self.max_tilt_deg.is_finite() || !(0.0..=90.0).contains(&self.max_tilt_deg) {
            return Err(PrearmError::InvalidConfig("max_tilt_deg"));
        }
        Ok(())
    }
}

pub const BIT_BATTERY: u32 = 1 << 0;
pub const BIT_GPS: u32 = 1 << 1;
pub const BIT_IMU: u32 = 1 << 2;
pub const BIT_THROTTLE: u32 = 1 << 3;
pub const BIT_TILT: u32 = 1 << 4;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PrearmReport {
    pub passed: bool,
    pub bitmask: u32,
    pub reasons: Vec<&'static str>,
}

pub fn check_prearm(cfg: &PrearmConfig, t: &PrearmTelemetry) -> Result<PrearmReport, PrearmError> {
    cfg.validate()?;
    let mut bitmask = 0u32;
    let mut reasons = Vec::new();
    if !t.battery_v.is_finite() || t.battery_v < cfg.min_battery_v {
        bitmask |= BIT_BATTERY;
        reasons.push("battery_low");
    }
    if t.gps_fix_type < cfg.min_gps_fix_type || !t.hdop.is_finite() || t.hdop > cfg.max_hdop {
        bitmask |= BIT_GPS;
        reasons.push("gps_unhealthy");
    }
    if !t.imu_calibrated {
        bitmask |= BIT_IMU;
        reasons.push("imu_uncalibrated");
    }
    if !t.rc_throttle.is_finite() || t.rc_throttle < 0.0 || t.rc_throttle > cfg.max_rc_throttle {
        bitmask |= BIT_THROTTLE;
        reasons.push("rc_throttle_not_low");
    }
    if !t.tilt_deg.is_finite() || t.tilt_deg.abs() > cfg.max_tilt_deg {
        bitmask |= BIT_TILT;
        reasons.push("tilt_exceeded");
    }
    Ok(PrearmReport {
        passed: bitmask == 0,
        bitmask,
        reasons,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn healthy_telemetry() -> PrearmTelemetry {
        PrearmTelemetry {
            battery_v: 16.2,
            gps_fix_type: 3,
            hdop: 1.1,
            imu_calibrated: true,
            rc_throttle: 0.0,
            tilt_deg: 2.5,
        }
    }

    #[test]
    fn all_checks_pass() {
        let rep = check_prearm(&PrearmConfig::default(), &healthy_telemetry()).unwrap();
        assert!(rep.passed);
        assert_eq!(rep.bitmask, 0);
        assert!(rep.reasons.is_empty());
    }

    #[test]
    fn multi_blocker_bitmask_and_reasons() {
        let t = PrearmTelemetry {
            battery_v: 13.5,
            gps_fix_type: 2,
            hdop: 3.0,
            imu_calibrated: false,
            rc_throttle: 0.2,
            tilt_deg: -20.0,
        };
        let rep = check_prearm(&PrearmConfig::default(), &t).unwrap();
        assert!(!rep.passed);
        assert_eq!(
            rep.bitmask,
            BIT_BATTERY | BIT_GPS | BIT_IMU | BIT_THROTTLE | BIT_TILT
        );
        assert_eq!(rep.reasons.len(), 5);
    }

    #[test]
    fn invalid_config_rejected() {
        let mut cfg = PrearmConfig::default();
        cfg.max_hdop = f64::NAN;
        assert_eq!(
            check_prearm(&cfg, &healthy_telemetry()),
            Err(PrearmError::InvalidConfig("max_hdop"))
        );
    }

    #[test]
    fn non_finite_telemetry_blocked() {
        let mut t = healthy_telemetry();
        t.battery_v = f64::NAN;
        t.tilt_deg = f64::INFINITY;
        let rep = check_prearm(&PrearmConfig::default(), &t).unwrap();
        assert_eq!(rep.bitmask, BIT_BATTERY | BIT_TILT);
    }
}
