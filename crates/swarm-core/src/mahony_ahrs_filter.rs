//! 6-DOF quaternion Mahony complementary AHRS filter.

/// Configuration parameters for [`MahonyAhrsFilter`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MahonyConfig {
    /// Proportional gain (rad/s per unit error).
    pub kp: f64,
    /// Integral gain (rad/s^2 per unit error).
    pub ki: f64,
}

impl Default for MahonyConfig {
    fn default() -> Self {
        Self { kp: 1.0, ki: 0.05 }
    }
}

/// 6-DOF Mahony complementary filter with PI gyro-bias estimation.
#[derive(Debug, Clone, PartialEq)]
pub struct MahonyAhrsFilter {
    pub config: MahonyConfig,
    /// Unit quaternion [w, x, y, z].
    pub q: [f64; 4],
    /// Integral error accumulator [ex_int, ey_int, ez_int].
    pub e_int: [f64; 3],
}

impl MahonyAhrsFilter {
    /// Create a new filter with identity orientation, validating gains.
    pub fn new(config: MahonyConfig) -> Result<Self, &'static str> {
        if !config.kp.is_finite() || config.kp < 0.0 {
            return Err("kp must be finite and non-negative");
        }
        if !config.ki.is_finite() || config.ki < 0.0 {
            return Err("ki must be finite and non-negative");
        }
        Ok(Self {
            config,
            q: [1.0, 0.0, 0.0, 0.0],
            e_int: [0.0; 3],
        })
    }

    pub(crate) fn validate_step(
        gyro: [f64; 3],
        accel: [f64; 3],
        dt: f64,
    ) -> Result<(), &'static str> {
        if !dt.is_finite() || dt <= 0.0 {
            return Err("dt must be finite and positive");
        }
        if !gyro.iter().all(|v| v.is_finite()) || !accel.iter().all(|v| v.is_finite()) {
            return Err("imu readings must be finite");
        }
        Ok(())
    }

    /// Update attitude quaternion with gyro (rad/s) and accel (m/s^2 or g) over dt (s).
    pub fn update(
        &mut self,
        gyro: [f64; 3],
        accel: [f64; 3],
        dt: f64,
    ) -> Result<[f64; 4], &'static str> {
        Self::validate_step(gyro, accel, dt)?;
        let [mut gx, mut gy, mut gz] = gyro;
        let a_norm = (accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]).sqrt();
        if a_norm > 1e-12 {
            let [ax, ay, az] = [accel[0] / a_norm, accel[1] / a_norm, accel[2] / a_norm];
            let [qw, qx, qy, qz] = self.q;
            let vx = 2.0 * (qx * qz - qw * qy);
            let vy = 2.0 * (qw * qx + qy * qz);
            let vz = qw * qw - qx * qx - qy * qy + qz * qz;
            let ex = ay * vz - az * vy;
            let ey = az * vx - ax * vz;
            let ez = ax * vy - ay * vx;
            self.e_int[0] += self.config.ki * ex * dt;
            self.e_int[1] += self.config.ki * ey * dt;
            self.e_int[2] += self.config.ki * ez * dt;
            gx += self.config.kp * ex + self.e_int[0];
            gy += self.config.kp * ey + self.e_int[1];
            gz += self.config.kp * ez + self.e_int[2];
        }
        let [qw, qx, qy, qz] = self.q;
        let half_dt = 0.5 * dt;
        let nw = qw + (-qx * gx - qy * gy - qz * gz) * half_dt;
        let nx = qx + (qw * gx + qy * gz - qz * gy) * half_dt;
        let ny = qy + (qw * gy - qx * gz + qz * gx) * half_dt;
        let nz = qz + (qw * gz + qx * gy - qy * gx) * half_dt;
        let norm = (nw * nw + nx * nx + ny * ny + nz * nz).sqrt();
        self.q = [nw / norm, nx / norm, ny / norm, nz / norm];
        Ok(self.q)
    }

    /// Return [roll, pitch, yaw] in radians (ZYX intrinsic convention).
    pub fn euler_rpy(&self) -> [f64; 3] {
        let [w, x, y, z] = self.q;
        let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
        let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
        let pitch = sinp.asin();
        let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
        [roll, pitch, yaw]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_inputs() {
        assert!(MahonyAhrsFilter::new(MahonyConfig { kp: -0.1, ki: 0.0 }).is_err());
        assert!(MahonyAhrsFilter::new(MahonyConfig {
            kp: 1.0,
            ki: f64::NAN
        })
        .is_err());
        let mut f = MahonyAhrsFilter::new(MahonyConfig::default()).unwrap();
        assert!(f.update([0.0; 3], [0.0, 0.0, 9.81], 0.0).is_err());
        assert!(f
            .update([f64::NAN, 0.0, 0.0], [0.0, 0.0, 9.81], 0.01)
            .is_err());
    }

    #[test]
    fn converges_to_tilted_gravity_and_keeps_unit_norm() {
        let mut f = MahonyAhrsFilter::new(MahonyConfig { kp: 2.0, ki: 0.1 }).unwrap();
        let roll_target = 0.3_f64;
        let accel = [0.0, roll_target.sin() * 9.81, roll_target.cos() * 9.81];
        for _ in 0..400 {
            let q = f.update([0.0; 3], accel, 0.01).unwrap();
            let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
            assert!((norm - 1.0).abs() < 1e-12);
        }
        let [roll, pitch, _] = f.euler_rpy();
        assert!((roll - roll_target).abs() < 0.02);
        assert!(pitch.abs() < 0.02);
    }

    #[test]
    fn compensates_constant_gyro_bias() {
        let mut f = MahonyAhrsFilter::new(MahonyConfig { kp: 2.0, ki: 0.5 }).unwrap();
        for _ in 0..600 {
            f.update([0.05, -0.03, 0.0], [0.0, 0.0, 9.81], 0.01)
                .unwrap();
        }
        let [roll, pitch, _] = f.euler_rpy();
        assert!(roll.abs() < 0.02);
        assert!(pitch.abs() < 0.02);
    }
}
