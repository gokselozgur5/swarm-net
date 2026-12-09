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

/// Pre-integrated IMU delta state in keyframe start frame.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuPreintegrator {
    pub bias: ImuBias,
    pub delta_pos: [f64; 3],
    pub delta_vel: [f64; 3],
    pub delta_rot: [f64; 3],
    pub delta_q: [f64; 4],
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
            delta_q: [1.0, 0.0, 0.0, 0.0],
            dt_total: 0.0,
            sample_count: 0,
        }
    }

    pub fn reset(&mut self, bias: ImuBias) {
        *self = Self::new(bias);
    }
}

fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

fn quat_from_rotvec(rv: [f64; 3]) -> [f64; 4] {
    let angle = (rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]).sqrt();
    if angle < 1e-12 {
        return [1.0, 0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2]];
    }
    let half = 0.5 * angle;
    let s = half.sin() / angle;
    [half.cos(), rv[0] * s, rv[1] * s, rv[2] * s]
}

fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [qw, qx, qy, qz] = q;
    let [vx, vy, vz] = v;
    let tx = 2.0 * (qy * vz - qz * vy);
    let ty = 2.0 * (qz * vx - qx * vz);
    let tz = 2.0 * (qx * vy - qy * vx);
    [
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    ]
}

fn rotvec_from_quat(q: [f64; 4]) -> [f64; 3] {
    let sign = if q[0] < 0.0 { -1.0 } else { 1.0 };
    let (w, x, y, z) = (q[0] * sign, q[1] * sign, q[2] * sign, q[3] * sign);
    let v_norm = (x * x + y * y + z * z).sqrt();
    if v_norm < 1e-12 {
        return [2.0 * x, 2.0 * y, 2.0 * z];
    }
    let scale = 2.0 * v_norm.atan2(w) / v_norm;
    [x * scale, y * scale, z * scale]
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
        let acc = [
            sample.accel[0] - self.bias.accel[0],
            sample.accel[1] - self.bias.accel[1],
            sample.accel[2] - self.bias.accel[2],
        ];
        let gyr = [
            sample.gyro[0] - self.bias.gyro[0],
            sample.gyro[1] - self.bias.gyro[1],
            sample.gyro[2] - self.bias.gyro[2],
        ];
        let acc_world = quat_rotate(self.delta_q, acc);
        for i in 0..3 {
            self.delta_pos[i] += self.delta_vel[i] * dt + 0.5 * acc_world[i] * dt * dt;
            self.delta_vel[i] += acc_world[i] * dt;
        }
        let dq_step = quat_from_rotvec([gyr[0] * dt, gyr[1] * dt, gyr[2] * dt]);
        self.delta_q = quat_mul(self.delta_q, dq_step);
        self.delta_rot = rotvec_from_quat(self.delta_q);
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
        assert!((pre.delta_vel[0] - (1.0 + 0.1_f64.cos())).abs() < 1e-12);
        assert!((pre.delta_vel[1] - 0.1_f64.sin()).abs() < 1e-12);
        assert!((pre.delta_pos[0] - (0.75 + 0.25 * 0.1_f64.cos())).abs() < 1e-12);
        assert!((pre.delta_pos[1] - 0.25 * 0.1_f64.sin()).abs() < 1e-12);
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

    #[test]
    fn regression_issue_1083_rotating_accel_gravity_and_so3_composition() {
        let half_pi = core::f64::consts::FRAC_PI_2;
        let mut yaw = ImuPreintegrator::new(ImuBias::default());
        for _ in 0..10_000 {
            yaw.integrate(ImuSample {
                dt: 1e-4,
                accel: [1.0, 0.0, 0.0],
                gyro: [0.0, 0.0, half_pi],
            })
            .unwrap();
        }
        let frac_2_pi = core::f64::consts::FRAC_2_PI;
        assert!((yaw.delta_vel[0] - frac_2_pi).abs() < 5e-4);
        assert!((yaw.delta_vel[1] - frac_2_pi).abs() < 5e-4);
        assert!((yaw.delta_pos[0] - 0.4053).abs() < 5e-4);
        assert!((yaw.delta_pos[1] - 0.2313).abs() < 5e-4);

        let mut roll = ImuPreintegrator::new(ImuBias::default());
        let g = 9.81;
        for k in 0..10_000 {
            let theta = half_pi * (k as f64) * 1e-4;
            roll.integrate(ImuSample {
                dt: 1e-4,
                accel: [0.0, g * theta.sin(), g * theta.cos()],
                gyro: [half_pi, 0.0, 0.0],
            })
            .unwrap();
        }
        assert!(roll.delta_vel[0].abs() < 1e-6);
        assert!(roll.delta_vel[1].abs() < 2e-3);
        assert!((roll.delta_vel[2] - g).abs() < 2e-3);

        let mut composed = ImuPreintegrator::new(ImuBias::default());
        for gyro in [[half_pi, 0.0, 0.0], [0.0, half_pi, 0.0]] {
            composed
                .integrate(ImuSample {
                    dt: 1.0,
                    accel: [0.0; 3],
                    gyro,
                })
                .unwrap();
        }
        let expected_comp = (2.0 * core::f64::consts::FRAC_PI_3) / 3.0_f64.sqrt();
        for c in composed.delta_rot {
            assert!((c - expected_comp).abs() < 1e-9);
        }
    }
}
