//! Barometric altitude estimation, QNH calibration, and variometer filtering.

/// Standard ISA sea-level pressure in hectopascals (hPa).
pub const ISA_SEA_LEVEL_HPA: f64 = 1013.25;

/// Errors returned by barometric altitude calculations.
#[derive(Debug, Clone, PartialEq)]
pub enum BaroError {
    InvalidPressure,
    InvalidQnh,
    InvalidDt,
}

/// Configuration for the barometric altimeter filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroConfig {
    pub qnh_hpa: f64,
    pub alt_alpha: f64,
    pub vario_alpha: f64,
}

impl Default for BaroConfig {
    fn default() -> Self {
        Self {
            qnh_hpa: ISA_SEA_LEVEL_HPA,
            alt_alpha: 0.35,
            vario_alpha: 0.25,
        }
    }
}

/// Filtered barometric altitude and vertical speed output.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroReading {
    pub pressure_hpa: f64,
    pub altitude_m: f64,
    pub vertical_speed_mps: f64,
}

/// Convert static pressure (hPa) to altitude (m) using the ISA hypsometric formula.
pub fn pressure_to_altitude(pressure_hpa: f64, qnh_hpa: f64) -> Result<f64, BaroError> {
    if !pressure_hpa.is_finite() || pressure_hpa <= 0.0 {
        return Err(BaroError::InvalidPressure);
    }
    if !qnh_hpa.is_finite() || qnh_hpa <= 0.0 {
        return Err(BaroError::InvalidQnh);
    }
    Ok(44330.0 * (1.0 - (pressure_hpa / qnh_hpa).powf(0.19029495718)))
}

/// Compute QNH sea-level pressure (hPa) from measured pressure and known field elevation.
pub fn calibrate_qnh(pressure_hpa: f64, known_altitude_m: f64) -> Result<f64, BaroError> {
    if !pressure_hpa.is_finite() || pressure_hpa <= 0.0 {
        return Err(BaroError::InvalidPressure);
    }
    let ratio = 1.0 - (known_altitude_m / 44330.0);
    if !ratio.is_finite() || ratio <= 0.0 {
        return Err(BaroError::InvalidQnh);
    }
    let qnh = pressure_hpa / ratio.powf(1.0 / 0.19029495718);
    if !qnh.is_finite() || qnh <= 0.0 {
        return Err(BaroError::InvalidQnh);
    }
    Ok(qnh)
}

/// Stateful barometric altimeter with EMA altitude and variometer filtering.
#[derive(Debug, Clone)]
pub struct BaroAltimeter {
    config: BaroConfig,
    altitude_m: Option<f64>,
    vertical_speed_mps: f64,
}

impl BaroAltimeter {
    pub fn new(config: BaroConfig) -> Self {
        Self {
            config,
            altitude_m: None,
            vertical_speed_mps: 0.0,
        }
    }

    pub fn set_qnh(&mut self, qnh_hpa: f64) -> Result<(), BaroError> {
        if !qnh_hpa.is_finite() || qnh_hpa <= 0.0 {
            return Err(BaroError::InvalidQnh);
        }
        if let Some(alt) = self.altitude_m {
            let ratio = (self.config.qnh_hpa / qnh_hpa).powf(0.19029495718);
            self.altitude_m = Some(44330.0 * (1.0 - ratio) + ratio * alt);
            self.vertical_speed_mps *= ratio;
        }
        self.config.qnh_hpa = qnh_hpa;
        Ok(())
    }

    pub fn update(&mut self, pressure_hpa: f64, dt_s: f64) -> Result<BaroReading, BaroError> {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(BaroError::InvalidDt);
        }
        let raw_alt = pressure_to_altitude(pressure_hpa, self.config.qnh_hpa)?;
        let prev_alt = self.altitude_m.unwrap_or(raw_alt);
        let filtered_alt = prev_alt + self.config.alt_alpha * (raw_alt - prev_alt);
        let raw_vario = (filtered_alt - prev_alt) / dt_s;
        self.vertical_speed_mps += self.config.vario_alpha * (raw_vario - self.vertical_speed_mps);
        self.altitude_m = Some(filtered_alt);
        Ok(BaroReading {
            pressure_hpa,
            altitude_m: filtered_alt,
            vertical_speed_mps: self.vertical_speed_mps,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sea_level_pressure_gives_zero_altitude() {
        let alt = pressure_to_altitude(ISA_SEA_LEVEL_HPA, ISA_SEA_LEVEL_HPA).unwrap();
        assert!(alt.abs() < 1e-6);
    }

    #[test]
    fn calibrate_qnh_roundtrips_altitude() {
        let qnh = calibrate_qnh(950.0, 500.0).unwrap();
        let alt = pressure_to_altitude(950.0, qnh).unwrap();
        assert!((alt - 500.0).abs() < 1e-3);
    }

    #[test]
    fn invalid_inputs_return_errors() {
        assert_eq!(
            pressure_to_altitude(0.0, 1013.25),
            Err(BaroError::InvalidPressure)
        );
        assert_eq!(
            pressure_to_altitude(1013.25, -1.0),
            Err(BaroError::InvalidQnh)
        );
        let mut altimeter = BaroAltimeter::new(BaroConfig::default());
        assert_eq!(altimeter.update(1013.25, 0.0), Err(BaroError::InvalidDt));
    }

    #[test]
    fn altimeter_tracks_climb_and_positive_vario() {
        let mut altimeter = BaroAltimeter::new(BaroConfig::default());
        let r1 = altimeter.update(1013.25, 0.1).unwrap();
        let r2 = altimeter.update(1001.29, 0.1).unwrap();
        assert!(r2.altitude_m > r1.altitude_m);
        assert!(r2.vertical_speed_mps > 0.0);
    }

    #[test]
    fn set_qnh_does_not_create_phantom_vario() {
        let mut altimeter = BaroAltimeter::new(BaroConfig::default());
        for _ in 0..100 {
            altimeter.update(1000.0, 0.1).unwrap();
        }
        altimeter.set_qnh(1012.25).unwrap();
        let expected_alt = pressure_to_altitude(1000.0, 1012.25).unwrap();
        for _ in 0..5 {
            let reading = altimeter.update(1000.0, 0.1).unwrap();
            assert!(
                reading.vertical_speed_mps.abs() < 1e-6,
                "unexpected phantom vario: {}",
                reading.vertical_speed_mps
            );
            assert!((reading.altitude_m - expected_alt).abs() < 1e-6);
        }
    }

    #[test]
    fn calibrate_qnh_rejects_overflow_near_tropopause() {
        assert_eq!(calibrate_qnh(f64::MAX, 40000.0), Err(BaroError::InvalidQnh));
    }
}
