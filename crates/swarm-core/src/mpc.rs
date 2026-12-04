//! Receding-horizon Model Predictive Control (MPC) for 3D point-mass kinematics.

use crate::vec3::Vec3;

/// Errors returned by MPC configuration or solver invocations.
#[derive(Debug, Clone, PartialEq)]
pub enum MpcError {
    InvalidHorizon,
    InvalidTimeStep,
    InvalidWeight,
    EmptyReference,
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
        let weights_ok = self.pos_weight >= 0.0
            && self.vel_weight >= 0.0
            && self.accel_weight > 0.0
            && self.max_accel > 0.0
            && self.max_speed > 0.0;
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
        let n = self.config.horizon;
        let mut u = vec![Vec3::ZERO; n];
        for _ in 0..self.config.iterations {
            let (xs, vs) = self.rollout(pos, vel, &u);
            let grads = self.backward_grad(&xs, &vs, &u, refs);
            for (uk, gk) in u.iter_mut().zip(grads.iter()) {
                let next = *uk - *gk * self.config.step_size;
                *uk = clamp_mag(next, self.config.max_accel);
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
            let next_v = clamp_mag(prev_v + ak * dt, self.config.max_speed);
            let next_x = prev_x + prev_v * dt + ak * (0.5 * dt * dt);
            vs.push(next_v);
            xs.push(next_x);
        }
        (xs, vs)
    }

    fn backward_grad(&self, xs: &[Vec3], vs: &[Vec3], u: &[Vec3], refs: &[Vec3]) -> Vec<Vec3> {
        let dt = self.config.dt;
        let mut grads = vec![Vec3::ZERO; u.len()];
        let mut lx = Vec3::ZERO;
        let mut lv = Vec3::ZERO;
        for k in (0..u.len()).rev() {
            let target = refs[k.min(refs.len() - 1)];
            lx = lx + (xs[k + 1] - target) * (2.0 * self.config.pos_weight);
            lv = lv + vs[k + 1] * (2.0 * self.config.vel_weight);
            grads[k] = u[k] * (2.0 * self.config.accel_weight) + lv * dt + lx * (0.5 * dt * dt);
            lv = lv + lx * dt;
        }
        grads
    }

    fn compute_cost(&self, xs: &[Vec3], vs: &[Vec3], u: &[Vec3], refs: &[Vec3]) -> f64 {
        u.iter()
            .enumerate()
            .map(|(k, &uk)| {
                let target = refs[k.min(refs.len() - 1)];
                let dp = xs[k + 1] - target;
                let v = vs[k + 1];
                self.config.pos_weight * dp.dot(dp)
                    + self.config.vel_weight * v.dot(v)
                    + self.config.accel_weight * uk.dot(uk)
            })
            .sum()
    }
}

fn clamp_mag(v: Vec3, max_mag: f64) -> Vec3 {
    let len = v.length();
    if len > max_mag && len > 1e-12 {
        v * (max_mag / len)
    } else {
        v
    }
}
