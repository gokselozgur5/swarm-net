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
            Self::InvalidTemperature => f.write_str("temperature must be finite and above -273.15 C"),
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
        Self { temp_drift_pa_per_c: 0.0, max_bias_shift_pa: 250.0 }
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
        Ok(Self { config, qfe_pa: None, ref_temp_c: None, bias_shift_pa: 0.0 })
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
