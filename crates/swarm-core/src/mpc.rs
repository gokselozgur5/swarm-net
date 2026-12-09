//! Receding-horizon Model Predictive Control (MPC) for 3D point-mass kinematics.

use crate::vec3::Vec3;

/// Errors returned by MPC configuration or solver invocations.
#[derive(Debug, Clone, PartialEq)]
pub enum MpcError {
    InvalidHorizon,
    InvalidTimeStep,
    InvalidWeight,
    EmptyReference,
    NonFiniteInput,
}

/// Tuning parameters and physical bounds for `MpcController`.
#[derive(Debug, Clone, PartialEq)]
pub struct MpcConfig {
    pub horizon: usize,
    pub dt: f64,
    pub pos_weight: f64,
    pub vel_weight: f64,
    pub accel_weight: f64,
    pub max_accel: f64,
    pub max_speed: f64,
    pub iterations: usize,
    pub step_size: f64,
}

impl Default for MpcConfig {
    fn default() -> Self {
        Self {
            horizon: 8,
            dt: 0.1,
            pos_weight: 4.0,
            vel_weight: 0.5,
            accel_weight: 0.1,
            max_accel: 10.0,
            max_speed: 15.0,
            iterations: 20,
            step_size: 0.15,
        }
    }
}

impl MpcConfig {
    /// Validates horizon, time step, and cost weights.
    pub fn validate(&self) -> Result<(), MpcError> {
        if self.horizon == 0 {
            return Err(MpcError::InvalidHorizon);
        }
        if !self.dt.is_finite() || self.dt <= 0.0 {
            return Err(MpcError::InvalidTimeStep);
        }
        let weights_ok = self.pos_weight.is_finite()
            && self.pos_weight >= 0.0
            && self.vel_weight.is_finite()
            && self.vel_weight >= 0.0
            && self.accel_weight.is_finite()
            && self.accel_weight > 0.0
            && self.max_accel.is_finite()
            && self.max_accel > 0.0
            && self.max_speed.is_finite()
            && self.max_speed > 0.0
            && self.step_size.is_finite()
            && self.step_size > 0.0;
        if !weights_ok {
            return Err(MpcError::InvalidWeight);
        }
        Ok(())
    }
}

/// Output of a single receding-horizon MPC solve step.
#[derive(Debug, Clone, PartialEq)]
pub struct MpcSolution {
    pub command_accel: Vec3,
    pub predicted_pos: Vec3,
    pub predicted_vel: Vec3,
    pub cost: f64,
}

/// Receding-horizon MPC tracker using projected gradient descent.
#[derive(Debug, Clone)]
pub struct MpcController {
    pub config: MpcConfig,
}

impl MpcController {
    /// Creates a validated `MpcController`.
    pub fn new(config: MpcConfig) -> Result<Self, MpcError> {
        config.validate()?;
        Ok(Self { config })
    }

    /// Solves for the optimal acceleration sequence and returns the first command.
    pub fn solve(&self, pos: Vec3, vel: Vec3, refs: &[Vec3]) -> Result<MpcSolution, MpcError> {
        if refs.is_empty() {
            return Err(MpcError::EmptyReference);
        }
        let is_finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
        if !is_finite(pos) || !is_finite(vel) || !refs.iter().copied().all(is_finite) {
            return Err(MpcError::NonFiniteInput);
        }
        let n = self.config.horizon;
        let mut u = vec![Vec3::default(); n];
        for _ in 0..self.config.iterations {
            let (xs, vs) = self.rollout(pos, vel, &u);
            let grads = self.backward_grad(&xs, &vs, &u, refs);
            for (uk, gk) in u.iter_mut().zip(grads.iter()) {
                let next = uk.sub(gk.scale(self.config.step_size));
                *uk = next.clamp_norm(self.config.max_accel);
            }
        }
        let (xs, vs) = self.rollout(pos, vel, &u);
        let cost = self.compute_cost(&xs, &vs, &u, refs);
        Ok(MpcSolution {
            command_accel: u[0],
            predicted_pos: xs[1],
            predicted_vel: vs[1],
            cost,
        })
    }

    fn rollout(&self, pos: Vec3, vel: Vec3, u: &[Vec3]) -> (Vec<Vec3>, Vec<Vec3>) {
        let dt = self.config.dt;
        let mut xs = Vec::with_capacity(u.len() + 1);
        let mut vs = Vec::with_capacity(u.len() + 1);
        xs.push(pos);
        vs.push(vel);
        for &ak in u {
            let prev_x = *xs.last().unwrap();
            let prev_v = *vs.last().unwrap();
            let next_v = prev_v.add(ak.scale(dt)).clamp_norm(self.config.max_speed);
            let next_x = prev_x.add(prev_v.scale(dt)).add(ak.scale(0.5 * dt * dt));
            vs.push(next_v);
            xs.push(next_x);
        }
        (xs, vs)
    }

    fn backward_grad(&self, xs: &[Vec3], vs: &[Vec3], u: &[Vec3], refs: &[Vec3]) -> Vec<Vec3> {
        let dt = self.config.dt;
        let mut grads = vec![Vec3::default(); u.len()];
        let mut lx = Vec3::default();
        let mut lv = Vec3::default();
        for k in (0..u.len()).rev() {
            let target = refs[k.min(refs.len() - 1)];
            lx = lx.add(xs[k + 1].sub(target).scale(2.0 * self.config.pos_weight));
            lv = lv.add(vs[k + 1].scale(2.0 * self.config.vel_weight));
            grads[k] = u[k]
                .scale(2.0 * self.config.accel_weight)
                .add(lv.scale(dt))
                .add(lx.scale(0.5 * dt * dt));
            lv = lv.add(lx.scale(dt));
        }
        grads
    }

    fn compute_cost(&self, xs: &[Vec3], vs: &[Vec3], u: &[Vec3], refs: &[Vec3]) -> f64 {
        u.iter()
            .enumerate()
            .map(|(k, &uk)| {
                let target = refs[k.min(refs.len() - 1)];
                let dp = xs[k + 1].sub(target);
                let v = vs[k + 1];
                self.config.pos_weight * dp.dot(dp)
                    + self.config.vel_weight * v.dot(v)
                    + self.config.accel_weight * uk.dot(uk)
            })
            .sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config() {
        let mut cfg = MpcConfig::default();
        cfg.horizon = 0;
        assert_eq!(
            MpcController::new(cfg).unwrap_err(),
            MpcError::InvalidHorizon
        );

        let mut cfg = MpcConfig::default();
        cfg.dt = -0.1;
        assert_eq!(
            MpcController::new(cfg).unwrap_err(),
            MpcError::InvalidTimeStep
        );
    }

    #[test]
    fn rejects_empty_reference() {
        let mpc = MpcController::new(MpcConfig::default()).unwrap();
        assert_eq!(
            mpc.solve(Vec3::default(), Vec3::default(), &[])
                .unwrap_err(),
            MpcError::EmptyReference
        );
    }

    #[test]
    fn steers_toward_target_within_accel_bound() {
        let cfg = MpcConfig::default();
        let mpc = MpcController::new(cfg.clone()).unwrap();
        let target = Vec3::new(10.0, 0.0, 0.0);
        let sol = mpc
            .solve(Vec3::default(), Vec3::default(), &[target])
            .unwrap();
        assert!(sol.command_accel.x > 0.0);
        assert!(sol.command_accel.norm() <= cfg.max_accel + 1e-9);
        assert!(sol.predicted_pos.x > 0.0);
    }

    #[test]
    fn closed_loop_converges_to_waypoint() {
        let mpc = MpcController::new(MpcConfig::default()).unwrap();
        let target = Vec3::new(5.0, -3.0, 2.0);
        let mut pos = Vec3::default();
        let mut vel = Vec3::default();
        for _ in 0..80 {
            let sol = mpc.solve(pos, vel, &[target]).unwrap();
            pos = sol.predicted_pos;
            vel = sol.predicted_vel;
        }
        assert!(pos.sub(target).norm() < 0.25);
    }

    #[test]
    fn rejects_non_finite_config_and_invalid_step_size() {
        let mut cfg = MpcConfig::default();
        cfg.pos_weight = f64::NAN;
        assert!(cfg.validate().is_err());

        let mut cfg = MpcConfig::default();
        cfg.max_accel = f64::INFINITY;
        assert!(cfg.validate().is_err());

        let mut cfg = MpcConfig::default();
        cfg.step_size = 0.0;
        assert!(cfg.validate().is_err());

        let mut cfg = MpcConfig::default();
        cfg.step_size = f64::NAN;
        assert!(cfg.validate().is_err());
    }

    #[test]
    fn rejects_non_finite_solve_inputs() {
        let mpc = MpcController::new(MpcConfig::default()).unwrap();
        let bad = Vec3::new(f64::NAN, 0.0, 0.0);
        assert!(mpc.solve(bad, Vec3::default(), &[Vec3::default()]).is_err());
        assert!(mpc.solve(Vec3::default(), bad, &[Vec3::default()]).is_err());
        assert!(mpc.solve(Vec3::default(), Vec3::default(), &[bad]).is_err());
    }
}
