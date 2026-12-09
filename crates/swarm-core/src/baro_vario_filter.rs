#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroVarioConfig {
    pub kp: f64,
    pub ki: f64,
    pub min_dt: f64,
}

impl Default for BaroVarioConfig {
    fn default() -> Self {
        Self {
            kp: 2.0,
            ki: 0.5,
            min_dt: 1e-4,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaroVarioError {
    InvalidInput,
    InvalidDt,
    InvalidConfig,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroVarioState {
    pub altitude_m: f64,
    pub climb_rate_mps: f64,
    pub accel_bias_mps2: f64,
}

#[derive(Debug, Clone)]
pub struct BaroVarioFilter {
    pub(crate) config: BaroVarioConfig,
    pub(crate) altitude_m: f64,
    pub(crate) climb_rate_mps: f64,
    pub(crate) accel_bias_mps2: f64,
    pub(crate) initialized: bool,
}

impl BaroVarioFilter {
    pub fn new(config: BaroVarioConfig) -> Result<Self, BaroVarioError> {
        if !config.kp.is_finite()
            || !config.ki.is_finite()
            || !config.min_dt.is_finite()
            || config.kp <= 0.0
            || config.ki < 0.0
            || config.min_dt <= 0.0
        {
            return Err(BaroVarioError::InvalidConfig);
        }
        Ok(Self {
            config,
            altitude_m: 0.0,
            climb_rate_mps: 0.0,
            accel_bias_mps2: 0.0,
            initialized: false,
        })
    }

    pub fn state(&self) -> BaroVarioState {
        BaroVarioState {
            altitude_m: self.altitude_m,
            climb_rate_mps: self.climb_rate_mps,
            accel_bias_mps2: self.accel_bias_mps2,
        }
    }

    pub fn reset(&mut self) {
        self.altitude_m = 0.0;
        self.climb_rate_mps = 0.0;
        self.accel_bias_mps2 = 0.0;
        self.initialized = false;
    }

    pub fn update(
        &mut self,
        baro_alt_m: f64,
        accel_z_mps2: f64,
        dt_s: f64,
    ) -> Result<BaroVarioState, BaroVarioError> {
        validate_step(baro_alt_m, accel_z_mps2, dt_s, self.config.min_dt)?;
        if !self.initialized {
            self.altitude_m = baro_alt_m;
            self.climb_rate_mps = 0.0;
            self.accel_bias_mps2 = 0.0;
            self.initialized = true;
            return Ok(self.state());
        }
        let err = baro_alt_m - self.altitude_m;
        self.climb_rate_mps += (accel_z_mps2 - self.accel_bias_mps2 + self.config.ki * err) * dt_s;
        self.altitude_m += (self.climb_rate_mps + self.config.kp * err) * dt_s;
        Ok(self.state())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_invalid_config_and_guards() {
        assert_eq!(
            BaroVarioFilter::new(BaroVarioConfig {
                kp: 0.0,
                ki: 0.5,
                min_dt: 1e-4
            })
            .unwrap_err(),
            BaroVarioError::InvalidConfig
        );
        let mut f = BaroVarioFilter::new(BaroVarioConfig::default()).unwrap();
        assert_eq!(
            f.update(f64::NAN, 0.0, 0.02),
            Err(BaroVarioError::InvalidInput)
        );
        assert_eq!(
            f.update(100.0, f64::INFINITY, 0.02),
            Err(BaroVarioError::InvalidInput)
        );
        assert_eq!(f.update(100.0, 0.0, 0.0), Err(BaroVarioError::InvalidDt));
    }

    #[test]
    fn test_steady_climb_and_reset() {
        let mut f = BaroVarioFilter::new(BaroVarioConfig::default()).unwrap();
        let dt = 0.02;
        for i in 0..500 {
            let alt = 100.0 + 2.0 * (i as f64) * dt;
            let _ = f.update(alt, 0.0, dt).unwrap();
        }
        let s = f.state();
        assert!((s.climb_rate_mps - 2.0).abs() < 0.15);
        assert!((s.altitude_m - 119.96).abs() < 0.25);
        f.reset();
        assert_eq!(
            f.state(),
            BaroVarioState {
                altitude_m: 0.0,
                climb_rate_mps: 0.0,
                accel_bias_mps2: 0.0
            }
        );
    }
}

pub(crate) fn validate_step(
    baro_alt_m: f64,
    accel_z_mps2: f64,
    dt_s: f64,
    min_dt: f64,
) -> Result<(), BaroVarioError> {
    if !baro_alt_m.is_finite() || !accel_z_mps2.is_finite() {
        return Err(BaroVarioError::InvalidInput);
    }
    if !dt_s.is_finite() || dt_s < min_dt {
        return Err(BaroVarioError::InvalidDt);
    }
    Ok(())
}
