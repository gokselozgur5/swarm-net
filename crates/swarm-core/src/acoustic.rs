//! Acoustic Time-Difference-of-Arrival (TDOA) bearing and localization.

use crate::vec3::Vec3;

/// Default speed of sound in dry air at 20 C (m/s).
pub const DEFAULT_SPEED_OF_SOUND: f64 = 343.0;

/// Errors returned by acoustic localization operations.
#[derive(Debug, Clone, PartialEq)]
pub enum AcousticError {
    InsufficientMics,
    InvalidSpeedOfSound,
    SingularGeometry,
}

/// Configuration for acoustic array processing.
#[derive(Debug, Clone, Copy)]
pub struct AcousticConfig {
    pub speed_of_sound: f64,
    pub min_snr_db: f64,
}

impl Default for AcousticConfig {
    fn default() -> Self {
        Self {
            speed_of_sound: DEFAULT_SPEED_OF_SOUND,
            min_snr_db: 6.0,
        }
    }
}

/// A 3D microphone array used for TDOA bearing estimation.
#[derive(Debug, Clone)]
pub struct MicArray {
    pub positions: Vec<Vec3>,
    pub config: AcousticConfig,
}

impl MicArray {
    /// Creates a new microphone array after validating geometry and sound speed.
    pub fn new(positions: Vec<Vec3>, config: AcousticConfig) -> Result<Self, AcousticError> {
        if positions.len() < 3 {
            return Err(AcousticError::InsufficientMics);
        }
        if !config.speed_of_sound.is_finite() || config.speed_of_sound <= 0.0 {
            return Err(AcousticError::InvalidSpeedOfSound);
        }
        Ok(Self { positions, config })
    }

    /// Computes expected TDOA (seconds) between mic `i` and mic `j` for a source at `src`.
    pub fn expected_tdoa(&self, i: usize, j: usize, src: Vec3) -> f64 {
        let di = dist(self.positions[i], src);
        let dj = dist(self.positions[j], src);
        (di - dj) / self.config.speed_of_sound
    }

    /// Estimates a unit bearing vector from arrival times at each microphone.
    pub fn estimate_bearing(&self, arrival_times: &[f64]) -> Result<Vec3, AcousticError> {
        if arrival_times.len() != self.positions.len() {
            return Err(AcousticError::InsufficientMics);
        }
        let (mut dx, mut dy, mut dz) = (0.0, 0.0, 0.0);
        for i in 0..self.positions.len() {
            for j in (i + 1)..self.positions.len() {
                let (vx, vy, vz) = (
                    self.positions[j].x - self.positions[i].x,
                    self.positions[j].y - self.positions[i].y,
                    self.positions[j].z - self.positions[i].z,
                );
                let norm = (vx * vx + vy * vy + vz * vz).sqrt();
                if norm > 1e-9 {
                    let w = ((arrival_times[i] - arrival_times[j]) * self.config.speed_of_sound)
                        / (norm * norm);
                    dx += vx * w;
                    dy += vy * w;
                    dz += vz * w;
                }
            }
        }
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        if len < 1e-9 {
            return Err(AcousticError::SingularGeometry);
        }
        Ok(Vec3::new(dx / len, dy / len, dz / len))
    }
}

fn dist(a: Vec3, b: Vec3) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_insufficient_mics_and_bad_speed() {
        let cfg = AcousticConfig::default();
        assert_eq!(
            MicArray::new(vec![Vec3::new(0.0, 0.0, 0.0)], cfg).unwrap_err(),
            AcousticError::InsufficientMics
        );
        let bad_cfg = AcousticConfig {
            speed_of_sound: -1.0,
            ..cfg
        };
        assert_eq!(
            MicArray::new(vec![Vec3::default(); 3], bad_cfg).unwrap_err(),
            AcousticError::InvalidSpeedOfSound
        );
    }

    #[test]
    fn estimates_bearing_toward_far_source() {
        let mics = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        let arr = MicArray::new(mics, AcousticConfig::default()).unwrap();
        let src = Vec3::new(100.0, 0.0, 0.0);
        let times: Vec<f64> = arr
            .positions
            .iter()
            .map(|p| dist(*p, src) / arr.config.speed_of_sound)
            .collect();
        let bearing = arr.estimate_bearing(&times).unwrap();
        assert!(bearing.x > 0.8);
        assert!(bearing.y.abs() < 0.4);
    }

    #[test]
    fn unbiased_bearing_on_asymmetric_and_planar_arrays_and_rejects_non_finite() {
        let p = |x, y, z| Vec3::new(x, y, z);
        let cfg = AcousticConfig::default();
        let arr3d = MicArray::new(
            vec![p(0., 0., 0.), p(1., 0., 0.), p(0., 1., 0.), p(0., 0., 1.)],
            cfg,
        )
        .unwrap();
        let s2 = std::f64::consts::FRAC_1_SQRT_2;
        for (src, exp) in [
            (p(1e6, 0., 0.), p(1., 0., 0.)),
            (p(7e5, 7e5, 0.), p(s2, s2, 0.)),
        ] {
            let t: Vec<f64> = arr3d
                .positions
                .iter()
                .map(|m| dist(*m, src) / 343.0)
                .collect();
            let b = arr3d.estimate_bearing(&t).unwrap();
            let err = (b.x * exp.x + b.y * exp.y + b.z * exp.z)
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();
            assert!(err < 0.1, "err={err}");
        }
        let planar = MicArray::new(vec![p(0., 0., 0.), p(1., 0., 0.), p(0., 1., 0.)], cfg).unwrap();
        let tp: Vec<f64> = planar
            .positions
            .iter()
            .map(|m| dist(*m, p(1e6, 0., 0.)) / 343.0)
            .collect();
        let bp = planar.estimate_bearing(&tp).unwrap();
        assert!(bp.x.clamp(-1.0, 1.0).acos().to_degrees() < 0.1);
        assert!(arr3d.estimate_bearing(&[f64::NAN, 0.0, 0.0, 0.0]).is_err());
        assert!(arr3d
            .estimate_bearing(&[f64::INFINITY, 0.0, 0.0, 0.0])
            .is_err());
    }
}
