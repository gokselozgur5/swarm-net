//! 1D constant-velocity Kalman filter with Mahalanobis gating and Joseph-form update.

/// Error returned on invalid filter configuration or step inputs.
#[derive(Debug, Clone, PartialEq)]
pub enum Kalman1DError {
    NonFiniteInput(&'static str),
    NonPositiveValue(&'static str),
}

/// Configuration for [`ScalarKalmanFilter1D`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Kalman1DConfig {
    pub process_accel_var: f64,
    pub measurement_var: f64,
    pub mahalanobis_gate_sq: Option<f64>,
}

/// 1D constant-velocity Kalman filter tracking `[position, velocity]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScalarKalmanFilter1D {
    pub state: [f64; 2],
    pub cov: [[f64; 2]; 2],
    pub config: Kalman1DConfig,
}

pub(crate) fn check_finite(val: f64, name: &'static str) -> Result<f64, Kalman1DError> {
    if val.is_finite() {
        Ok(val)
    } else {
        Err(Kalman1DError::NonFiniteInput(name))
    }
}

pub(crate) fn check_positive(val: f64, name: &'static str) -> Result<f64, Kalman1DError> {
    check_finite(val, name)?;
    if val > 0.0 {
        Ok(val)
    } else {
        Err(Kalman1DError::NonPositiveValue(name))
    }
}

impl ScalarKalmanFilter1D {
    /// Creates a new filter after validating variances, gate, and initial state.
    pub fn new(
        init_pos: f64,
        init_vel: f64,
        init_pos_var: f64,
        init_vel_var: f64,
        config: Kalman1DConfig,
    ) -> Result<Self, Kalman1DError> {
        check_finite(init_pos, "init_pos")?;
        check_finite(init_vel, "init_vel")?;
        let p00 = check_positive(init_pos_var, "init_pos_var")?;
        let p11 = check_positive(init_vel_var, "init_vel_var")?;
        check_positive(config.process_accel_var, "process_accel_var")?;
        check_positive(config.measurement_var, "measurement_var")?;
        if let Some(gate) = config.mahalanobis_gate_sq {
            check_positive(gate, "mahalanobis_gate_sq")?;
        }
        Ok(Self {
            state: [init_pos, init_vel],
            cov: [[p00, 0.0], [0.0, p11]],
            config,
        })
    }

    /// Propagates state and covariance forward by `dt` seconds.
    pub fn predict(&mut self, dt: f64) -> Result<(), Kalman1DError> {
        let dt = check_positive(dt, "dt")?;
        self.state[0] += self.state[1] * dt;
        let p = self.cov;
        let dt2 = dt * dt;
        let dt3 = dt2 * dt;
        let q = self.config.process_accel_var;
        let p00 = p[0][0] + dt * (p[1][0] + p[0][1]) + dt2 * p[1][1] + 0.25 * q * dt2 * dt2;
        let p01 = p[0][1] + dt * p[1][1] + 0.5 * q * dt3;
        let p10 = p[1][0] + dt * p[1][1] + 0.5 * q * dt3;
        let p11 = p[1][1] + q * dt2;
        self.cov = [[p00, p01], [p10, p11]];
        Ok(())
    }

    /// Updates state with position `z` using Mahalanobis gating and Joseph-form covariance.
    pub fn update(&mut self, z: f64) -> Result<bool, Kalman1DError> {
        let z = check_finite(z, "measurement")?;
        let y = z - self.state[0];
        let r = self.config.measurement_var;
        let s = self.cov[0][0] + r;
        if let Some(gate) = self.config.mahalanobis_gate_sq {
            if (y * y) / s > gate {
                return Ok(false);
            }
        }
        let k0 = self.cov[0][0] / s;
        let k1 = self.cov[1][0] / s;
        self.state[0] += k0 * y;
        self.state[1] += k1 * y;
        let (a, c) = (1.0 - k0, -k1);
        let p = self.cov;
        let t00 = a * p[0][0];
        let t01 = a * p[0][1];
        let t10 = c * p[0][0] + p[1][0];
        let t11 = c * p[0][1] + p[1][1];
        self.cov = [
            [t00 * a + k0 * r * k0, t00 * c + t01 + k0 * r * k1],
            [t10 * a + k1 * r * k0, t10 * c + t11 + k1 * r * k1],
        ];
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(gate: Option<f64>) -> Kalman1DConfig {
        Kalman1DConfig {
            process_accel_var: 0.1,
            measurement_var: 0.5,
            mahalanobis_gate_sq: gate,
        }
    }

    #[test]
    fn rejects_invalid_inputs() {
        assert_eq!(
            ScalarKalmanFilter1D::new(f64::NAN, 0.0, 1.0, 1.0, cfg(None)),
            Err(Kalman1DError::NonFiniteInput("init_pos"))
        );
        assert_eq!(
            ScalarKalmanFilter1D::new(0.0, 0.0, 0.0, 1.0, cfg(None)),
            Err(Kalman1DError::NonPositiveValue("init_pos_var"))
        );
        let mut kf = ScalarKalmanFilter1D::new(0.0, 0.0, 1.0, 1.0, cfg(None)).unwrap();
        assert_eq!(kf.predict(0.0), Err(Kalman1DError::NonPositiveValue("dt")));
        assert_eq!(
            kf.update(f64::INFINITY),
            Err(Kalman1DError::NonFiniteInput("measurement"))
        );
    }

    #[test]
    fn tracks_constant_velocity_and_gates_outliers() {
        let mut kf = ScalarKalmanFilter1D::new(0.0, 2.0, 1.0, 1.0, cfg(Some(9.0))).unwrap();
        for step in 1..=5 {
            kf.predict(0.1).unwrap();
            assert!(kf.update(0.2 * step as f64).unwrap());
        }
        assert!((kf.state[0] - 1.0).abs() < 0.2);
        let snap = kf;
        assert!(!kf.update(50.0).unwrap());
        assert_eq!(kf, snap);
        assert!((kf.cov[0][1] - kf.cov[1][0]).abs() < 1e-12);
        assert!(kf.cov[0][0] > 0.0 && kf.cov[1][1] > 0.0);
    }
}
