//! 3D vertical-cylinder flight-volume geofence with altitude bounds and radial clamp.

use std::fmt;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CylinderGeofenceError {
    NonFiniteInput,
    NonPositiveRadius,
    InvertedAltitudeBounds,
    InvalidBrakeMargin,
}

impl fmt::Display for CylinderGeofenceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "all geofence parameters must be finite"),
            Self::NonPositiveRadius => write!(f, "radius must be strictly positive"),
            Self::InvertedAltitudeBounds => write!(f, "min_alt must be strictly less than max_alt"),
            Self::InvalidBrakeMargin => write!(f, "brake_margin must be >= 0 and < radius"),
        }
    }
}

impl std::error::Error for CylinderGeofenceError {}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeofenceStatus {
    Inside,
    Warning,
    Breached,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderGeofenceConfig {
    pub center_x: f64,
    pub center_y: f64,
    pub radius: f64,
    pub min_alt: f64,
    pub max_alt: f64,
    pub brake_margin: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderGeofence {
    pub config: CylinderGeofenceConfig,
}

impl CylinderGeofence {
    pub fn new(config: CylinderGeofenceConfig) -> Result<Self, CylinderGeofenceError> {
        let vals = [
            config.center_x,
            config.center_y,
            config.radius,
            config.min_alt,
            config.max_alt,
            config.brake_margin,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(CylinderGeofenceError::NonFiniteInput);
        }
        if config.radius <= 0.0 {
            return Err(CylinderGeofenceError::NonPositiveRadius);
        }
        if config.min_alt >= config.max_alt {
            return Err(CylinderGeofenceError::InvertedAltitudeBounds);
        }
        if config.brake_margin < 0.0 || config.brake_margin >= config.radius {
            return Err(CylinderGeofenceError::InvalidBrakeMargin);
        }
        Ok(Self { config })
    }

    pub fn classify(
        &self,
        x: f64,
        y: f64,
        alt: f64,
    ) -> Result<GeofenceStatus, CylinderGeofenceError> {
        if !x.is_finite() || !y.is_finite() || !alt.is_finite() {
            return Err(CylinderGeofenceError::NonFiniteInput);
        }
        let c = self.config;
        let dist = (x - c.center_x).hypot(y - c.center_y);
        if dist > c.radius || alt < c.min_alt || alt > c.max_alt {
            return Ok(GeofenceStatus::Breached);
        }
        let warn_r = c.radius - c.brake_margin;
        let warn_min_alt = c.min_alt + c.brake_margin;
        let warn_max_alt = c.max_alt - c.brake_margin;
        if dist > warn_r || alt < warn_min_alt || alt > warn_max_alt {
            return Ok(GeofenceStatus::Warning);
        }
        Ok(GeofenceStatus::Inside)
    }

    pub fn clamp(&self, x: f64, y: f64, alt: f64) -> Result<[f64; 3], CylinderGeofenceError> {
        if !x.is_finite() || !y.is_finite() || !alt.is_finite() {
            return Err(CylinderGeofenceError::NonFiniteInput);
        }
        let c = self.config;
        let dx = x - c.center_x;
        let dy = y - c.center_y;
        let dist = dx.hypot(dy);
        let (cx, cy) = if dist > c.radius {
            let scale = c.radius / dist;
            (c.center_x + dx * scale, c.center_y + dy * scale)
        } else {
            (x, y)
        };
        let calt = alt.clamp(c.min_alt, c.max_alt);
        Ok([cx, cy, calt])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fence() -> CylinderGeofence {
        CylinderGeofence::new(CylinderGeofenceConfig {
            center_x: 10.0,
            center_y: -5.0,
            radius: 50.0,
            min_alt: 10.0,
            max_alt: 100.0,
            brake_margin: 5.0,
        })
        .unwrap()
    }

    #[test]
    fn rejects_invalid_configs() {
        let base = fence().config;
        assert_eq!(
            CylinderGeofence::new(CylinderGeofenceConfig {
                radius: 0.0,
                ..base
            }),
            Err(CylinderGeofenceError::NonPositiveRadius)
        );
        assert_eq!(
            CylinderGeofence::new(CylinderGeofenceConfig {
                min_alt: 100.0,
                max_alt: 100.0,
                ..base
            }),
            Err(CylinderGeofenceError::InvertedAltitudeBounds)
        );
        assert_eq!(
            CylinderGeofence::new(CylinderGeofenceConfig {
                brake_margin: 50.0,
                ..base
            }),
            Err(CylinderGeofenceError::InvalidBrakeMargin)
        );
        assert_eq!(
            CylinderGeofence::new(CylinderGeofenceConfig {
                center_x: f64::NAN,
                ..base
            }),
            Err(CylinderGeofenceError::NonFiniteInput)
        );
    }

    #[test]
    fn classifies_inside_warning_and_breached() {
        let f = fence();
        assert_eq!(f.classify(10.0, -5.0, 50.0), Ok(GeofenceStatus::Inside));
        assert_eq!(f.classify(57.0, -5.0, 50.0), Ok(GeofenceStatus::Warning));
        assert_eq!(f.classify(10.0, -5.0, 12.0), Ok(GeofenceStatus::Warning));
        assert_eq!(f.classify(65.0, -5.0, 50.0), Ok(GeofenceStatus::Breached));
        assert_eq!(f.classify(10.0, -5.0, 105.0), Ok(GeofenceStatus::Breached));
    }

    #[test]
    fn clamps_radial_and_altitude_breaches() {
        let f = fence();
        assert_eq!(f.clamp(15.0, -5.0, 50.0), Ok([15.0, -5.0, 50.0]));
        let clamped = f.clamp(110.0, -5.0, 150.0).unwrap();
        assert!((clamped[0] - 60.0).abs() < 1e-9);
        assert!((clamped[1] + 5.0).abs() < 1e-9);
        assert!((clamped[2] - 100.0).abs() < 1e-9);
    }
}
