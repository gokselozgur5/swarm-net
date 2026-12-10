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
}
