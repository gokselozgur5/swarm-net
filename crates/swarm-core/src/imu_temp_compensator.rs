//! Polynomial temperature-dependent IMU bias and scale compensator.

/// Errors returned by IMU temperature compensation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuTempError {
    InvalidTemperature,
    TemperatureOutOfRange,
    InvalidSample,
    InvalidConfig,
}

/// Configuration for 2nd-order polynomial IMU temperature compensation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuTempConfig {
    pub ref_temp_c: f64,
    pub min_temp_c: f64,
    pub max_temp_c: f64,
    pub gyro_bias: [[f64; 3]; 3],
    pub gyro_scale: [[f64; 3]; 3],
    pub accel_bias: [[f64; 3]; 3],
    pub accel_scale: [[f64; 3]; 3],
}

/// Raw or compensated IMU measurement at a given temperature.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub temp_c: f64,
    pub gyro: [f64; 3],
    pub accel: [f64; 3],
}

impl ImuTempConfig {
    /// Validate temperature against finite and range bounds, returning delta T.
    pub fn validate_temp(&self, temp_c: f64) -> Result<f64, ImuTempError> {
        if !self.ref_temp_c.is_finite()
            || !self.min_temp_c.is_finite()
            || !self.max_temp_c.is_finite()
            || self.min_temp_c > self.max_temp_c
        {
            return Err(ImuTempError::InvalidConfig);
        }
        if !temp_c.is_finite() {
            return Err(ImuTempError::InvalidTemperature);
        }
        if temp_c < self.min_temp_c || temp_c > self.max_temp_c {
            return Err(ImuTempError::TemperatureOutOfRange);
        }
        Ok(temp_c - self.ref_temp_c)
    }
}

fn eval_poly2(c: &[f64; 3], dt: f64) -> Result<f64, ImuTempError> {
    if !c[0].is_finite() || !c[1].is_finite() || !c[2].is_finite() {
        return Err(ImuTempError::InvalidConfig);
    }
    Ok(c[0] + c[1] * dt + c[2] * dt * dt)
}

fn compensate_axes(
    raw: &[f64; 3],
    bias_poly: &[[f64; 3]; 3],
    scale_poly: &[[f64; 3]; 3],
    dt: f64,
) -> Result<[f64; 3], ImuTempError> {
    let mut out = [0.0; 3];
    for i in 0..3 {
        if !raw[i].is_finite() {
            return Err(ImuTempError::InvalidSample);
        }
        let bias = eval_poly2(&bias_poly[i], dt)?;
        let scale = eval_poly2(&scale_poly[i], dt)?;
        out[i] = (raw[i] - bias) * scale;
    }
    Ok(out)
}

/// Apply 2nd-order polynomial temperature bias and scale compensation.
pub fn compensate_imu(cfg: &ImuTempConfig, sample: &ImuSample) -> Result<ImuSample, ImuTempError> {
    let dt = cfg.validate_temp(sample.temp_c)?;
    let gyro = compensate_axes(&sample.gyro, &cfg.gyro_bias, &cfg.gyro_scale, dt)?;
    let accel = compensate_axes(&sample.accel, &cfg.accel_bias, &cfg.accel_scale, dt)?;
    Ok(ImuSample {
        temp_c: sample.temp_c,
        gyro,
        accel,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_cfg() -> ImuTempConfig {
        ImuTempConfig {
            ref_temp_c: 25.0,
            min_temp_c: -40.0,
            max_temp_c: 85.0,
            gyro_bias: [[0.1, 0.01, 0.001], [0.0; 3], [0.0; 3]],
            gyro_scale: [[1.0, 0.002, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            accel_bias: [[0.0; 3], [0.2, -0.01, 0.0], [0.0; 3]],
            accel_scale: [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
        }
    }

    #[test]
    fn compensates_poly2_bias_and_scale() {
        let cfg = base_cfg();
        let s = ImuSample {
            temp_c: 35.0,
            gyro: [1.3, 0.5, -0.5],
            accel: [0.0, 1.1, 9.81],
        };
        let out = compensate_imu(&cfg, &s).unwrap();
        assert!((out.gyro[0] - (1.3 - 0.3) * 1.02).abs() < 1e-12);
        assert!((out.accel[1] - (1.1 - 0.1)).abs() < 1e-12);
    }

    #[test]
    fn guards_nan_inf_and_out_of_range() {
        let cfg = base_cfg();
        let mut s = ImuSample {
            temp_c: f64::NAN,
            gyro: [0.0; 3],
            accel: [0.0; 3],
        };
        assert_eq!(
            compensate_imu(&cfg, &s),
            Err(ImuTempError::InvalidTemperature)
        );
        s.temp_c = 100.0;
        assert_eq!(
            compensate_imu(&cfg, &s),
            Err(ImuTempError::TemperatureOutOfRange)
        );
        s.temp_c = 25.0;
        s.gyro[0] = f64::INFINITY;
        assert_eq!(compensate_imu(&cfg, &s), Err(ImuTempError::InvalidSample));
    }
}
