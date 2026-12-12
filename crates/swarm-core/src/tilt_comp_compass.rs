//! Roll/pitch tilt-compensated 3-axis magnetometer heading estimator.

/// Configuration for [`TiltCompCompass`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TiltCompConfig {
    /// Magnetic declination offset in radians (added to magnetic heading).
    pub declination_rad: f64,
    /// Minimum horizontal field norm required for a valid heading.
    pub min_horiz_norm: f64,
}

impl Default for TiltCompConfig {
    fn default() -> Self {
        Self {
            declination_rad: 0.0,
            min_horiz_norm: 1e-6,
        }
    }
}

/// Output of a tilt-compensated compass reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompassHeading {
    /// True heading in radians wrapped to `[0, 2*pi)`.
    pub heading_rad: f64,
    /// Horizontal magnetic field norm after tilt compensation.
    pub horiz_norm: f64,
}

/// Errors returned by [`TiltCompCompass`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompassError {
    /// One or more inputs were NaN or infinite.
    NonFiniteInput,
    /// Horizontal magnetic field norm is below the configured threshold.
    WeakHorizontalField,
}

/// Roll/pitch tilt-compensated 3-axis magnetometer heading estimator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TiltCompCompass {
    config: TiltCompConfig,
}

impl TiltCompCompass {
    /// Creates a new estimator with the given configuration.
    pub fn new(config: TiltCompConfig) -> Self {
        Self { config }
    }

    /// Estimates true heading from body-frame magnetometer `[mx, my, mz]` and roll/pitch (rad).
    pub fn estimate(
        &self,
        mag: [f64; 3],
        roll_rad: f64,
        pitch_rad: f64,
    ) -> Result<CompassHeading, CompassError> {
        if !mag.iter().all(|v| v.is_finite())
            || !roll_rad.is_finite()
            || !pitch_rad.is_finite()
            || !self.config.declination_rad.is_finite()
        {
            return Err(CompassError::NonFiniteInput);
        }
        let (sr, cr) = roll_rad.sin_cos();
        let (sp, cp) = pitch_rad.sin_cos();
        let xh = mag[0] * cp + mag[1] * sr * sp + mag[2] * cr * sp;
        let yh = mag[1] * cr - mag[2] * sr;
        let horiz_norm = xh.hypot(yh);
        if horiz_norm < self.config.min_horiz_norm {
            return Err(CompassError::WeakHorizontalField);
        }
        let raw = (-yh).atan2(xh) + self.config.declination_rad;
        let heading_rad = crate::angle_wrap_math::wrap_2pi(raw)
            .map_err(|_| CompassError::NonFiniteInput)?;
        Ok(CompassHeading {
            heading_rad,
            horiz_norm,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    #[test]
    fn cardinal_headings_flat() {
        let c = TiltCompCompass::new(TiltCompConfig::default());
        assert!(
            c.estimate([1.0, 0.0, 0.0], 0.0, 0.0)
                .unwrap()
                .heading_rad
                .abs()
                < 1e-12
        );
        let east = c.estimate([0.0, -1.0, 0.0], 0.0, 0.0).unwrap();
        assert!((east.heading_rad - FRAC_PI_2).abs() < 1e-12);
        let south = c.estimate([-1.0, 0.0, 0.0], 0.0, 0.0).unwrap();
        assert!((south.heading_rad - PI).abs() < 1e-12);
    }

    #[test]
    fn tilt_compensation_preserves_north() {
        let c = TiltCompCompass::new(TiltCompConfig::default());
        let (roll, pitch) = (0.35_f64, -0.25_f64);
        let (sr, cr) = roll.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let earth_n = [1.0, 0.0, 0.5];
        let mx = earth_n[0] * cp - earth_n[2] * sp;
        let my = earth_n[0] * sr * sp + earth_n[1] * cr + earth_n[2] * sr * cp;
        let mz = earth_n[0] * cr * sp - earth_n[1] * sr + earth_n[2] * cr * cp;
        let out = c.estimate([mx, my, mz], roll, pitch).unwrap();
        assert!(out.heading_rad.abs() < 1e-12 || (out.heading_rad - TAU).abs() < 1e-12);
        assert!((out.horiz_norm - 1.0).abs() < 1e-12);
    }

    #[test]
    fn tiny_negative_declination_wraps_north_to_zero() {
        let c = TiltCompCompass::new(TiltCompConfig {
            declination_rad: -1e-16,
            min_horiz_norm: 1e-6,
        });
        let heading = c
            .estimate([1.0, 0.0, 0.0], 0.0, 0.0)
            .unwrap()
            .heading_rad;
        assert_eq!(heading, 0.0);
        assert!(heading < TAU);
    }

    #[test]
    fn declination_and_error_guards() {
        let c = TiltCompCompass::new(TiltCompConfig {
            declination_rad: -0.2,
            min_horiz_norm: 1e-3,
        });
        let out = c.estimate([1.0, 0.0, 0.0], 0.0, 0.0).unwrap();
        assert!((out.heading_rad - (TAU - 0.2)).abs() < 1e-12);
        assert_eq!(
            c.estimate([f64::NAN, 0.0, 0.0], 0.0, 0.0),
            Err(CompassError::NonFiniteInput)
        );
        assert_eq!(
            c.estimate([0.0, 0.0, 1.0], 0.0, 0.0),
            Err(CompassError::WeakHorizontalField)
        );
    }
}
