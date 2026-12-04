//! Magnetometer hard-iron and soft-iron calibration primitives.

use crate::vec3::Vec3;

/// Configuration for magnetometer hard-iron offset and soft-iron 3x3 matrix.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagCalConfig {
    /// Hard-iron bias vector subtracted from raw readings.
    pub hard_iron_offset: Vec3,
    /// Soft-iron 3x3 correction matrix applied after hard-iron removal.
    pub soft_iron_matrix: [[f64; 3]; 3],
}

impl Default for MagCalConfig {
    fn default() -> Self {
        Self {
            hard_iron_offset: Vec3::new(0.0, 0.0, 0.0),
            soft_iron_matrix: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
    }
}

/// Applies hard-iron and soft-iron calibration to magnetometer samples.
#[derive(Debug, Clone, Copy)]
pub struct MagCalibrator {
    config: MagCalConfig,
}

impl MagCalibrator {
    /// Creates a new calibrator from the given configuration.
    pub fn new(config: MagCalConfig) -> Self {
        Self { config }
    }

    /// Calibrates a single raw magnetometer reading.
    pub fn calibrate(&self, raw: Vec3) -> Vec3 {
        let o = self.config.hard_iron_offset;
        let (cx, cy, cz) = (raw.x - o.x, raw.y - o.y, raw.z - o.z);
        let m = &self.config.soft_iron_matrix;
        Vec3::new(
            m[0][0] * cx + m[0][1] * cy + m[0][2] * cz,
            m[1][0] * cx + m[1][1] * cy + m[1][2] * cz,
            m[2][0] * cx + m[2][1] * cy + m[2][2] * cz,
        )
    }

    /// Calibrates a slice of raw magnetometer readings.
    pub fn calibrate_batch(&self, samples: &[Vec3]) -> Vec<Vec3> {
        samples.iter().map(|&s| self.calibrate(s)).collect()
    }
}

/// Computes tilt-compensated magnetic heading in radians in `[-PI, PI]`.
pub fn tilt_compensated_heading(mag: Vec3, roll_rad: f64, pitch_rad: f64) -> f64 {
    let (sr, cr) = roll_rad.sin_cos();
    let (sp, cp) = pitch_rad.sin_cos();
    let xh = mag.x * cp + mag.y * sr * sp + mag.z * cr * sp;
    let yh = mag.y * cr - mag.z * sr;
    (-yh).atan2(xh)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    #[test]
    fn default_config_is_identity() {
        let cal = MagCalibrator::new(MagCalConfig::default());
        let raw = Vec3::new(0.3, -0.4, 0.5);
        assert_eq!(cal.calibrate(raw), raw);
    }

    #[test]
    fn hard_and_soft_iron_calibration() {
        let cfg = MagCalConfig {
            hard_iron_offset: Vec3::new(1.0, -2.0, 0.5),
            soft_iron_matrix: [[2.0, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 1.0]],
        };
        let cal = MagCalibrator::new(cfg);
        let out = cal.calibrate_batch(&[Vec3::new(2.0, 0.0, 1.5)]);
        assert_eq!(out, vec![Vec3::new(2.0, 1.0, 1.0)]);
    }

    #[test]
    fn tilt_compensated_heading_cardinal_directions() {
        let north = tilt_compensated_heading(Vec3::new(1.0, 0.0, 0.0), 0.0, 0.0);
        let east = tilt_compensated_heading(Vec3::new(0.0, -1.0, 0.0), 0.0, 0.0);
        let south = tilt_compensated_heading(Vec3::new(-1.0, 0.0, 0.0), 0.0, 0.0);
        assert!(north.abs() < 1e-12);
        assert!((east - FRAC_PI_2).abs() < 1e-12);
        assert!((south.abs() - PI).abs() < 1e-12);
    }
}
