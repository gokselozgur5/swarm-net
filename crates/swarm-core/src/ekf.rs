//! 6-DOF constant-velocity Extended Kalman Filter for 3D position and velocity tracking.

use crate::vec3::Vec3;

/// Noise parameters for the 6-state EKF.
#[derive(Debug, Clone, Copy)]
pub struct EkfConfig {
    /// Process noise variance for position states.
    pub process_noise_pos: f64,
    /// Process noise variance for velocity states.
    pub process_noise_vel: f64,
    /// Measurement noise variance for 3D position observations.
    pub measurement_noise_pos: f64,
    /// Initial diagonal covariance for all states.
    pub initial_covariance: f64,
}

impl Default for EkfConfig {
    fn default() -> Self {
        Self {
            process_noise_pos: 0.01,
            process_noise_vel: 0.1,
            measurement_noise_pos: 0.5,
            initial_covariance: 1.0,
        }
    }
}

/// 6-state EKF: [px, py, pz, vx, vy, vz].
#[derive(Debug, Clone)]
pub struct Ekf6D {
    state: [f64; 6],
    cov: [[f64; 6]; 6],
    config: EkfConfig,
}

impl Ekf6D {
    /// Create a new 6-state EKF initialized at the given position and velocity.
    pub fn new(pos: Vec3, vel: Vec3, config: EkfConfig) -> Self {
        let mut cov = [[0.0; 6]; 6];
        for (i, row) in cov.iter_mut().enumerate() {
            row[i] = config.initial_covariance;
        }
        Self {
            state: [pos.x, pos.y, pos.z, vel.x, vel.y, vel.z],
            cov,
            config,
        }
    }
}

impl Ekf6D {
    /// Return estimated 3D position.
    pub fn position(&self) -> Vec3 {
        Vec3::new(self.state[0], self.state[1], self.state[2])
    }

    /// Return estimated 3D velocity.
    pub fn velocity(&self) -> Vec3 {
        Vec3::new(self.state[3], self.state[4], self.state[5])
    }

    /// Return trace of the state covariance matrix.
    pub fn covariance_trace(&self) -> f64 {
        (0..6).map(|i| self.cov[i][i]).sum()
    }

    /// Propagate state and covariance forward by `dt` seconds.
    pub fn predict(&mut self, dt: f64) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        for i in 0..3 {
            self.state[i] += self.state[i + 3] * dt;
        }
        let mut next_cov = [[0.0; 6]; 6];
        for i in 0..6 {
            for j in 0..6 {
                let mut sum = 0.0;
                for k in 0..6 {
                    let f_ik = if i == k {
                        1.0
                    } else if i + 3 == k {
                        dt
                    } else {
                        0.0
                    };
                    for l in 0..6 {
                        let f_jl = if j == l {
                            1.0
                        } else if j + 3 == l {
                            dt
                        } else {
                            0.0
                        };
                        sum += f_ik * self.cov[k][l] * f_jl;
                    }
                }
                next_cov[i][j] = sum;
            }
        }
        for i in 0..3 {
            next_cov[i][i] += self.config.process_noise_pos * dt;
            next_cov[i + 3][i + 3] += self.config.process_noise_vel * dt;
        }
        self.cov = next_cov;
    }
}

impl Ekf6D {
    /// Update state and covariance with a 3D position measurement.
    pub fn update_position(&mut self, measured: Vec3) {
        if !measured.x.is_finite() || !measured.y.is_finite() || !measured.z.is_finite() {
            return;
        }
        let z = [measured.x, measured.y, measured.z];
        let r = self.config.measurement_noise_pos;
        for axis in 0..3 {
            let s = self.cov[axis][axis] + r;
            if s <= 1e-12 {
                continue;
            }
            let k_pos = self.cov[axis][axis] / s;
            let k_vel = self.cov[axis + 3][axis] / s;
            let innovation = z[axis] - self.state[axis];
            self.state[axis] += k_pos * innovation;
            self.state[axis + 3] += k_vel * innovation;

            let p_pp = self.cov[axis][axis];
            let p_pv = self.cov[axis][axis + 3];
            let p_vp = self.cov[axis + 3][axis];
            let p_vv = self.cov[axis + 3][axis + 3];
            self.cov[axis][axis] = (1.0 - k_pos) * p_pp;
            self.cov[axis][axis + 3] = (1.0 - k_pos) * p_pv;
            self.cov[axis + 3][axis] = p_vp - k_vel * p_pp;
            self.cov[axis + 3][axis + 3] = p_vv - k_vel * p_pv;
        }
    }

    /// Reset state and covariance to a new initial estimate.
    pub fn reset(&mut self, pos: Vec3, vel: Vec3) {
        self.state = [pos.x, pos.y, pos.z, vel.x, vel.y, vel.z];
        self.cov = [[0.0; 6]; 6];
        for i in 0..6 {
            self.cov[i][i] = self.config.initial_covariance;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predict_advances_position_and_grows_covariance() {
        let mut ekf = Ekf6D::new(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, -1.0, 0.5),
            EkfConfig::default(),
        );
        let trace_before = ekf.covariance_trace();
        ekf.predict(0.5);
        assert!((ekf.position().x - 1.0).abs() < 1e-9);
        assert!((ekf.position().y + 0.5).abs() < 1e-9);
        assert!((ekf.position().z - 0.25).abs() < 1e-9);
        assert!(ekf.covariance_trace() > trace_before);
    }

    #[test]
    fn update_tracks_constant_velocity_and_reduces_covariance() {
        let mut ekf = Ekf6D::new(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
            EkfConfig::default(),
        );
        for step in 1..=25 {
            ekf.predict(0.1);
            let true_pos = Vec3::new(step as f64 * 0.2, 0.0, 0.0);
            ekf.update_position(true_pos);
        }
        assert!((ekf.position().x - 5.0).abs() < 0.2);
        assert!((ekf.velocity().x - 2.0).abs() < 0.2);
    }

    #[test]
    fn reset_restores_state_and_covariance() {
        let mut ekf = Ekf6D::new(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
            EkfConfig::default(),
        );
        ekf.predict(1.0);
        ekf.reset(Vec3::new(3.0, 4.0, 5.0), Vec3::new(1.0, 0.0, 0.0));
        assert_eq!(ekf.position(), Vec3::new(3.0, 4.0, 5.0));
        assert!((ekf.covariance_trace() - 6.0).abs() < 1e-9);
    }

    #[test]
    fn predict_and_update_ignore_non_finite_inputs() {
        let mut ekf = Ekf6D::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.5, -0.5, 0.25),
            EkfConfig::default(),
        );
        let trace_before = ekf.covariance_trace();

        ekf.predict(f64::NAN);
        ekf.predict(f64::INFINITY);
        ekf.update_position(Vec3::new(f64::NAN, 0.0, f64::INFINITY));

        assert_eq!(ekf.position(), Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(ekf.velocity(), Vec3::new(0.5, -0.5, 0.25));
        assert!((ekf.covariance_trace() - trace_before).abs() < 1e-9);
    }
}
