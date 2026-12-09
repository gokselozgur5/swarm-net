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
