//! Takeoff-field QFE barometric reference calibrator and AGL converter.

use core::fmt;

/// Errors returned by [`BaroQfeCalibrator`] operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaroQfeError {
    InvalidPressure,
    InvalidTemperature,
    InvalidConfig,
    NotCalibrated,
}

impl fmt::Display for BaroQfeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidPressure => f.write_str("pressure must be finite and positive"),
            Self::InvalidTemperature => {
                f.write_str("temperature must be finite and above -273.15 C")
            }
            Self::InvalidConfig => f.write_str("config parameters must be finite"),
            Self::NotCalibrated => f.write_str("QFE reference pressure has not been calibrated"),
        }
    }
}

impl std::error::Error for BaroQfeError {}

/// Configuration for QFE reference calibration and thermal drift compensation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroQfeConfig {
    pub temp_drift_pa_per_c: f64,
    pub max_bias_shift_pa: f64,
}

impl Default for BaroQfeConfig {
    fn default() -> Self {
        Self {
            temp_drift_pa_per_c: 0.0,
            max_bias_shift_pa: 250.0,
        }
    }
}

pub(crate) fn validate_pressure_pa(p_pa: f64) -> Result<f64, BaroQfeError> {
    if !p_pa.is_finite() || p_pa <= 0.0 {
        return Err(BaroQfeError::InvalidPressure);
    }
    Ok(p_pa)
}

pub(crate) fn validate_temp_c(t_c: f64) -> Result<f64, BaroQfeError> {
    if !t_c.is_finite() || t_c <= -273.15 {
        return Err(BaroQfeError::InvalidTemperature);
    }
    Ok(t_c)
}

const KELVIN_OFFSET: f64 = 273.15;
const LAPSE_RATE_K_PER_M: f64 = 0.0065;
const HYPSOMETRIC_EXP: f64 = 0.190_263_236_5;

/// Takeoff-field QFE reference calibrator with thermal-drift compensation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroQfeCalibrator {
    config: BaroQfeConfig,
    qfe_pa: Option<f64>,
    ref_temp_c: Option<f64>,
    bias_shift_pa: f64,
}

impl BaroQfeCalibrator {
    pub fn new(config: BaroQfeConfig) -> Result<Self, BaroQfeError> {
        if !config.temp_drift_pa_per_c.is_finite()
            || !config.max_bias_shift_pa.is_finite()
            || config.max_bias_shift_pa < 0.0
        {
            return Err(BaroQfeError::InvalidConfig);
        }
        Ok(Self {
            config,
            qfe_pa: None,
            ref_temp_c: None,
            bias_shift_pa: 0.0,
        })
    }

    pub fn tare(&mut self, pressure_pa: f64, temp_c: f64) -> Result<(), BaroQfeError> {
        self.qfe_pa = Some(validate_pressure_pa(pressure_pa)?);
        self.ref_temp_c = Some(validate_temp_c(temp_c)?);
        self.bias_shift_pa = 0.0;
        Ok(())
    }

    pub fn apply_bias_shift(&mut self, delta_pa: f64) -> Result<f64, BaroQfeError> {
        if !delta_pa.is_finite() {
            return Err(BaroQfeError::InvalidPressure);
        }
        let max_b = self.config.max_bias_shift_pa;
        self.bias_shift_pa = (self.bias_shift_pa + delta_pa).clamp(-max_b, max_b);
        Ok(self.bias_shift_pa)
    }

    pub fn agl_meters(&self, pressure_pa: f64, temp_c: f64) -> Result<f64, BaroQfeError> {
        let p = validate_pressure_pa(pressure_pa)?;
        let t = validate_temp_c(temp_c)?;
        let qfe = self.qfe_pa.ok_or(BaroQfeError::NotCalibrated)?;
        let ref_t = self.ref_temp_c.ok_or(BaroQfeError::NotCalibrated)?;
        let eff_qfe = validate_pressure_pa(
            qfe + self.bias_shift_pa + self.config.temp_drift_pa_per_c * (t - ref_t),
        )?;
        let t_k = t + KELVIN_OFFSET;
        Ok((t_k / LAPSE_RATE_K_PER_M) * (1.0 - (p / eff_qfe).powf(HYPSOMETRIC_EXP)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tare_and_zero_agl_at_takeoff() {
        let mut cal = BaroQfeCalibrator::new(BaroQfeConfig::default()).unwrap();
        assert_eq!(
            cal.agl_meters(101_325.0, 15.0),
            Err(BaroQfeError::NotCalibrated)
        );
        cal.tare(101_325.0, 15.0).unwrap();
        assert!(cal.agl_meters(101_325.0, 15.0).unwrap().abs() < 1e-9);
    }

    #[test]
    fn hypsometric_climb_and_drift_compensation() {
        let cfg = BaroQfeConfig {
            temp_drift_pa_per_c: 2.0,
            max_bias_shift_pa: 50.0,
        };
        let mut cal = BaroQfeCalibrator::new(cfg).unwrap();
        cal.tare(100_000.0, 20.0).unwrap();
        let climb = cal.agl_meters(98_800.0, 20.0).unwrap();
        assert!(climb > 95.0 && climb < 110.0);
        assert_eq!(cal.apply_bias_shift(80.0).unwrap(), 50.0);
        let agl_warm = cal.agl_meters(100_070.0, 30.0).unwrap();
        assert!(agl_warm.abs() < 1e-6);
    }

    #[test]
    fn rejects_invalid_inputs() {
        let mut cal = BaroQfeCalibrator::new(BaroQfeConfig::default()).unwrap();
        assert_eq!(cal.tare(f64::NAN, 15.0), Err(BaroQfeError::InvalidPressure));
        assert_eq!(cal.tare(0.0, 15.0), Err(BaroQfeError::InvalidPressure));
        assert_eq!(
            cal.tare(101_325.0, -273.15),
            Err(BaroQfeError::InvalidTemperature)
        );
        assert_eq!(
            cal.apply_bias_shift(f64::INFINITY),
            Err(BaroQfeError::InvalidPressure)
        );
    }
}
