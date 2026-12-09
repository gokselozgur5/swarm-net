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

    pub fn is_disarmed(&self) -> bool {
        self.disarm_latched
    }

    pub fn reason(&self) -> CrashReason {
        self.reason
    }

    pub fn reset(&mut self) {
        self.prev_accel_g = None;
        self.inversion_elapsed_s = 0.0;
        self.disarm_latched = false;
        self.reason = CrashReason::None;
    }

    pub fn update(
        &mut self,
        accel_g: [f64; 3],
        gyro_rad_s: [f64; 3],
        body_z_world_z: f64,
        dt_s: f64,
    ) -> Result<bool, CrashError> {
        if !dt_s.is_finite()
            || dt_s <= 0.0
            || !body_z_world_z.is_finite()
            || accel_g.iter().any(|v| !v.is_finite())
            || gyro_rad_s.iter().any(|v| !v.is_finite())
        {
            return Err(CrashError::InvalidInput);
        }
        if self.disarm_latched {
            return Ok(true);
        }
        let jerk_mag = self.prev_accel_g.map_or(0.0, |prev| {
            let dx = accel_g[0] - prev[0];
            let dy = accel_g[1] - prev[1];
            let dz = accel_g[2] - prev[2];
            (dx * dx + dy * dy + dz * dz).sqrt() / dt_s
        });
        self.prev_accel_g = Some(accel_g);
        let gyro_mag =
            (gyro_rad_s[0].powi(2) + gyro_rad_s[1].powi(2) + gyro_rad_s[2].powi(2)).sqrt();
        if jerk_mag >= self.config.accel_jerk_threshold_g_s {
            self.latch(CrashReason::HighGJerk);
        } else if gyro_mag >= self.config.gyro_sat_rad_s {
            self.latch(CrashReason::GyroSaturation);
        } else if body_z_world_z <= self.config.inversion_cos_threshold {
            self.inversion_elapsed_s += dt_s;
            if self.inversion_elapsed_s >= self.config.inversion_hold_s {
                self.latch(CrashReason::SustainedInversion);
            }
        } else {
            self.inversion_elapsed_s = 0.0;
        }
        Ok(self.disarm_latched)
    }

    fn latch(&mut self, reason: CrashReason) {
        self.disarm_latched = true;
        self.reason = reason;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> CrashConfig {
        CrashConfig {
            accel_jerk_threshold_g_s: 200.0,
            gyro_sat_rad_s: 25.0,
            inversion_cos_threshold: -0.5,
            inversion_hold_s: 0.3,
        }
    }

    #[test]
    fn rejects_invalid_config_and_inputs() {
        let mut bad = cfg();
        bad.accel_jerk_threshold_g_s = 0.0;
        assert_eq!(
            CrashImpactDetector::new(bad).unwrap_err(),
            CrashError::InvalidConfig
        );
        let mut det = CrashImpactDetector::new(cfg()).unwrap();
        assert_eq!(
            det.update([f64::NAN, 0.0, 1.0], [0.0; 3], 1.0, 0.01)
                .unwrap_err(),
            CrashError::InvalidInput
        );
        assert_eq!(
            det.update([0.0, 0.0, 1.0], [0.0; 3], 1.0, 0.0).unwrap_err(),
            CrashError::InvalidInput
        );
    }

    #[test]
    fn triggers_jerk_gyro_and_inversion_latch() {
        let mut det = CrashImpactDetector::new(cfg()).unwrap();
        assert!(!det.update([0.0, 0.0, 1.0], [0.0; 3], 1.0, 0.01).unwrap());
        assert!(det.update([0.0, 0.0, 4.0], [0.0; 3], 1.0, 0.01).unwrap());
        assert_eq!(det.reason(), CrashReason::HighGJerk);
        det.reset();
        assert!(!det.is_disarmed());
        assert!(det
            .update([0.0, 0.0, 1.0], [30.0, 0.0, 0.0], 1.0, 0.01)
            .unwrap());
        assert_eq!(det.reason(), CrashReason::GyroSaturation);
        det.reset();
        assert!(!det.update([0.0, 0.0, 1.0], [0.0; 3], -0.6, 0.2).unwrap());
        assert!(!det.update([0.0, 0.0, 1.0], [0.0; 3], 0.5, 0.05).unwrap());
        assert!(!det.update([0.0, 0.0, 1.0], [0.0; 3], -0.6, 0.2).unwrap());
        assert!(det.update([0.0, 0.0, 1.0], [0.0; 3], -0.6, 0.15).unwrap());
        assert_eq!(det.reason(), CrashReason::SustainedInversion);
    }
}
