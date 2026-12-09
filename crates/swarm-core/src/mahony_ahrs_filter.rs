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
}
