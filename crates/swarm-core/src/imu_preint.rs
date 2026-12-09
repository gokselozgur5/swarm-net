//! IMU pre-integration between keyframes with bias correction.

/// Raw IMU measurement at a single timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub dt: f64,
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
}

/// Constant accelerometer and gyroscope bias estimates.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ImuBias {
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
}

/// Errors produced during IMU pre-integration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuPreintError {
    NonPositiveDt,
    NonFiniteInput,
}

/// Pre-integrated IMU delta state in body frame.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuPreintegrator {
    pub bias: ImuBias,
    pub delta_pos: [f64; 3],
    pub delta_vel: [f64; 3],
    pub delta_rot: [f64; 3],
    pub dt_total: f64,
    pub sample_count: usize,
}

impl ImuPreintegrator {
    pub fn new(bias: ImuBias) -> Self {
        Self {
            bias,
            delta_pos: [0.0; 3],
            delta_vel: [0.0; 3],
            delta_rot: [0.0; 3],
            dt_total: 0.0,
            sample_count: 0,
        }
    }

    pub fn reset(&mut self, bias: ImuBias) {
        *self = Self::new(bias);
    }
}

impl ImuPreintegrator {
    /// Integrate a single IMU sample into the pre-integrated delta state.
    pub fn integrate(&mut self, sample: ImuSample) -> Result<(), ImuPreintError> {
        if !sample.dt.is_finite()
            || sample
                .accel
                .iter()
                .chain(sample.gyro.iter())
                .any(|v| !v.is_finite())
        {
            return Err(ImuPreintError::NonFiniteInput);
        }
        if sample.dt <= 0.0 {
            return Err(ImuPreintError::NonPositiveDt);
        }
        let dt = sample.dt;
        for i in 0..3 {
            let a = sample.accel[i] - self.bias.accel[i];
            let g = sample.gyro[i] - self.bias.gyro[i];
            self.delta_pos[i] += self.delta_vel[i] * dt + 0.5 * a * dt * dt;
            self.delta_vel[i] += a * dt;
            self.delta_rot[i] += g * dt;
        }
        self.dt_total += dt;
        self.sample_count += 1;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn integrates_constant_accel_with_bias() {
        let mut pre = ImuPreintegrator::new(ImuBias {
            accel: [0.1, 0.0, 0.0],
            gyro: [0.0, 0.0, 0.05],
        });
        let sample = ImuSample {
            dt: 0.5,
            accel: [2.1, 0.0, 0.0],
            gyro: [0.0, 0.0, 0.25],
        };
        pre.integrate(sample).unwrap();
        pre.integrate(sample).unwrap();
        assert!((pre.dt_total - 1.0).abs() < 1e-12);
        assert_eq!(pre.sample_count, 2);
        assert!((pre.delta_vel[0] - 2.0).abs() < 1e-12);
        assert!((pre.delta_pos[0] - 1.0).abs() < 1e-12);
        assert!((pre.delta_rot[2] - 0.2).abs() < 1e-12);
    }

    #[test]
    fn rejects_invalid_dt_and_non_finite() {
        let mut pre = ImuPreintegrator::new(ImuBias::default());
        assert_eq!(
            pre.integrate(ImuSample {
                dt: 0.0,
                accel: [0.0; 3],
                gyro: [0.0; 3]
            }),
            Err(ImuPreintError::NonPositiveDt)
        );
        assert_eq!(
            pre.integrate(ImuSample {
                dt: 0.1,
                accel: [f64::NAN, 0.0, 0.0],
                gyro: [0.0; 3]
            }),
            Err(ImuPreintError::NonFiniteInput)
        );
    }

    #[test]
    fn rotates_accel_and_composes_rotation_across_samples() {
        let mut pre = ImuPreintegrator::new(ImuBias::default());
        for _ in 0..1000 {
            pre.integrate(ImuSample {
                dt: 1e-3,
                accel: [1.0, 0.0, 0.0],
                gyro: [0.0, 0.0, 1.0],
            })
            .unwrap();
        }
        assert!((pre.delta_vel[0] - 0.8417).abs() < 1e-3);
        assert!((pre.delta_vel[1] - 0.4593).abs() < 1e-3);
        assert!((pre.delta_pos[0] - 0.4598).abs() < 1e-3);
        assert!((pre.delta_pos[1] - 0.1583).abs() < 1e-3);

        let mut half_turn = ImuPreintegrator::new(ImuBias::default());
        for _ in 0..1000 {
            half_turn
                .integrate(ImuSample {
                    dt: 1e-3,
                    accel: [1.0, 0.0, 0.0],
                    gyro: [0.0, 0.0, core::f64::consts::PI],
                })
                .unwrap();
        }
        assert!(half_turn.delta_vel[0].abs() < 2e-3);
        assert!((half_turn.delta_vel[1] - 2.0 / core::f64::consts::PI).abs() < 1e-3);

        let mut composed = ImuPreintegrator::new(ImuBias::default());
        let half_pi = core::f64::consts::FRAC_PI_2;
        composed
            .integrate(ImuSample {
                dt: 1.0,
                accel: [0.0; 3],
                gyro: [half_pi, 0.0, 0.0],
            })
            .unwrap();
        composed
            .integrate(ImuSample {
                dt: 1.0,
                accel: [0.0; 3],
                gyro: [0.0, half_pi, 0.0],
            })
            .unwrap();
        let angle = (composed.delta_rot[0].powi(2)
            + composed.delta_rot[1].powi(2)
            + composed.delta_rot[2].powi(2))
        .sqrt();
        assert!((angle - 2.0 * core::f64::consts::FRAC_PI_3).abs() < 1e-9);
    }
}
