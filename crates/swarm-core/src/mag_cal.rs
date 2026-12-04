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
            hard_iron_offset: Vec3::zero(),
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
        let centered = raw - self.config.hard_iron_offset;
        let m = &self.config.soft_iron_matrix;
        Vec3::new(
            m[0][0] * centered.x + m[0][1] * centered.y + m[0][2] * centered.z,
            m[1][0] * centered.x + m[1][1] * centered.y + m[1][2] * centered.z,
            m[2][0] * centered.x + m[2][1] * centered.y + m[2][2] * centered.z,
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
