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
        let heading_rad = raw.rem_euclid(std::f64::consts::TAU);
        Ok(CompassHeading {
            heading_rad,
            horiz_norm,
        })
    }
}
