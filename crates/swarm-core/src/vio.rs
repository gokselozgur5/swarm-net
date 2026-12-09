//! Visual-Inertial Odometry (VIO) state estimation.

use crate::vec3::Vec3;

/// Raw IMU measurement sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub accel_mps2: Vec3,
    pub gyro_rps: Vec3,
    pub dt_s: f64,
}

/// Visual feature observation in body-frame displacement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VisualFeature {
    pub delta_pos_m: Vec3,
    pub quality: f64,
    pub tracked_count: usize,
}

/// Configuration parameters for VIO fusion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VioConfig {
    pub gravity_mps2: f64,
    pub visual_gain: f64,
    pub min_features: usize,
    pub max_dt_s: f64,
}

impl Default for VioConfig {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.80665,
            visual_gain: 0.35,
            min_features: 8,
            max_dt_s: 0.2,
        }
    }
}

/// Current estimated VIO navigation state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct VioState {
    pub position_m: Vec3,
    pub velocity_mps: Vec3,
    pub confidence: f64,
}

/// Tightly-coupled visual-inertial odometry estimator.
#[derive(Debug, Clone)]
pub struct VioEstimator {
    config: VioConfig,
    state: VioState,
    last_visual_pos_m: Vec3,
    has_imu_since_visual: bool,
}

impl VioEstimator {
    /// Creates a new VIO estimator with the given configuration.
    pub fn new(config: VioConfig) -> Self {
        Self {
            config,
            state: VioState::default(),
            last_visual_pos_m: Vec3::default(),
            has_imu_since_visual: false,
        }
    }

    /// Returns the current estimated state.
    pub fn state(&self) -> VioState {
        self.state
    }

    /// Predicts state forward using an IMU sample.
    pub fn predict_imu(&mut self, sample: ImuSample) {
        if !(sample.dt_s > 0.0 && sample.dt_s <= self.config.max_dt_s)
            || !vec3_is_finite(sample.accel_mps2)
        {
            return;
        }
        let lin_accel = Vec3::new(
            sample.accel_mps2.x,
            sample.accel_mps2.y,
            sample.accel_mps2.z - self.config.gravity_mps2,
        );
        self.state.position_m = self
            .state
            .position_m
            .add(self.state.velocity_mps.scale(sample.dt_s))
            .add(lin_accel.scale(0.5 * sample.dt_s * sample.dt_s));
        self.state.velocity_mps = self.state.velocity_mps.add(lin_accel.scale(sample.dt_s));
        self.state.confidence = (self.state.confidence * 0.98).max(0.05);
        self.has_imu_since_visual = true;
    }

    /// Updates state using a visual feature displacement observation.
    pub fn update_visual(&mut self, obs: VisualFeature, dt_s: f64) {
        if !(dt_s > 0.0 && dt_s.is_finite())
            || obs.tracked_count < self.config.min_features
            || !(obs.quality > 0.0 && obs.quality.is_finite())
            || !vec3_is_finite(obs.delta_pos_m)
        {
            return;
        }
        let gain = (self.config.visual_gain * obs.quality.clamp(0.0, 1.0)).clamp(0.0, 1.0);
        let visual_vel = obs.delta_pos_m.scale(1.0 / dt_s);
        self.state.velocity_mps = self
            .state
            .velocity_mps
            .scale(1.0 - gain)
            .add(visual_vel.scale(gain));
        if self.has_imu_since_visual {
            let predicted_delta = self.state.position_m.sub(self.last_visual_pos_m);
            let innovation = obs.delta_pos_m.sub(predicted_delta);
            self.state.position_m = self.state.position_m.add(innovation.scale(gain));
        } else {
            self.state.position_m = self.state.position_m.add(obs.delta_pos_m);
        }
        self.last_visual_pos_m = self.state.position_m;
        self.has_imu_since_visual = false;
        self.state.confidence = (self.state.confidence * (1.0 - gain) + gain).clamp(0.0, 1.0);
    }
}

fn vec3_is_finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn imu_prediction_integrates_linear_acceleration() {
        let mut vio = VioEstimator::new(VioConfig::default());
        vio.predict_imu(ImuSample {
            accel_mps2: Vec3::new(2.0, 0.0, 9.80665),
            gyro_rps: Vec3::new(0.0, 0.0, 0.0),
            dt_s: 0.1,
        });
        let s = vio.state();
        assert!((s.velocity_mps.x - 0.2).abs() < 1e-6);
        assert!((s.position_m.x - 0.01).abs() < 1e-6);
        assert!(s.velocity_mps.z.abs() < 1e-6);
    }

    #[test]
    fn visual_update_fuses_velocity_and_rejects_low_features() {
        let mut vio = VioEstimator::new(VioConfig::default());
        vio.update_visual(
            VisualFeature {
                delta_pos_m: Vec3::new(1.0, 0.0, 0.0),
                quality: 1.0,
                tracked_count: 3,
            },
            0.1,
        );
        assert_eq!(vio.state().position_m.x, 0.0);

        vio.update_visual(
            VisualFeature {
                delta_pos_m: Vec3::new(1.0, 0.0, 0.0),
                quality: 1.0,
                tracked_count: 20,
            },
            0.1,
        );
        assert!(vio.state().velocity_mps.x > 3.0);
        assert!(vio.state().confidence > 0.3);
    }

    #[test]
    fn nan_and_non_finite_inputs_are_ignored() {
        let mut vio = VioEstimator::new(VioConfig::default());
        vio.predict_imu(ImuSample {
            accel_mps2: Vec3::new(0.0, 0.0, 9.80665),
            gyro_rps: Vec3::new(0.0, 0.0, 0.0),
            dt_s: f64::NAN,
        });
        vio.predict_imu(ImuSample {
            accel_mps2: Vec3::new(f64::NAN, 0.0, 9.80665),
            gyro_rps: Vec3::new(0.0, 0.0, 0.0),
            dt_s: 0.01,
        });
        vio.update_visual(
            VisualFeature {
                delta_pos_m: Vec3::new(0.01, 0.0, 0.0),
                quality: f64::NAN,
                tracked_count: 20,
            },
            0.01,
        );
        vio.update_visual(
            VisualFeature {
                delta_pos_m: Vec3::new(f64::NAN, 0.0, 0.0),
                quality: 1.0,
                tracked_count: 20,
            },
            0.01,
        );
        vio.update_visual(
            VisualFeature {
                delta_pos_m: Vec3::new(0.01, 0.0, 0.0),
                quality: 1.0,
                tracked_count: 20,
            },
            f64::NAN,
        );
        assert_eq!(vio.state(), VioState::default());
    }

    #[test]
    fn constant_velocity_imu_and_vision_tracks_position_without_drift() {
        let mut vio = VioEstimator::new(VioConfig::default());
        let imu = ImuSample {
            accel_mps2: Vec3::new(0.0, 0.0, 9.80665),
            gyro_rps: Vec3::default(),
            dt_s: 0.01,
        };
        let vis = VisualFeature {
            delta_pos_m: Vec3::new(0.1, 0.0, 0.0),
            quality: 1.0,
            tracked_count: 20,
        };
        let mut pos_at_10s = 0.0;
        for step in 1..=200 {
            for _ in 0..10 {
                vio.predict_imu(imu);
            }
            vio.update_visual(vis, 0.1);
            if step == 100 {
                pos_at_10s = vio.state().position_m.x;
            }
        }
        let s = vio.state();
        assert!((s.velocity_mps.x - 1.0).abs() < 1e-3);
        assert!((s.position_m.x - 20.0).abs() < 0.5);
        assert!(((s.position_m.x - pos_at_10s) - 10.0).abs() < 1e-3);
    }

    #[test]
    fn vision_only_tracks_full_displacement() {
        let mut vio = VioEstimator::new(VioConfig::default());
        let vis = VisualFeature {
            delta_pos_m: Vec3::new(0.1, 0.0, 0.0),
            quality: 1.0,
            tracked_count: 20,
        };
        for _ in 0..100 {
            vio.update_visual(vis, 0.1);
        }
        let s = vio.state();
        assert!((s.velocity_mps.x - 1.0).abs() < 1e-3);
        assert!((s.position_m.x - 10.0).abs() < 1e-3);
    }
}
