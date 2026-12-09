//! Pitot-static airspeed calibration and IAS/CAS/TAS conversion primitives.

use crate::propeller_efficiency::{
    isa_air_density_kg_m3, SEA_LEVEL_DENSITY_KG_M3, SEA_LEVEL_PRESSURE_PA,
};

pub const SEA_LEVEL_SPEED_OF_SOUND_MPS: f64 = 340.294;

#[derive(Debug, Clone, PartialEq)]
pub enum AirspeedCalError {
    InvalidPressure,
    InvalidCalibration,
    InvalidSpeed,
    InvalidDensity,
    InsufficientSamples,
    DegenerateFit,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitotCalibration {
    pub scale_factor: f64,
    pub zero_offset_pa: f64,
    pub max_dp_pa: f64,
}

impl Default for PitotCalibration {
    fn default() -> Self {
        Self {
            scale_factor: 1.0,
            zero_offset_pa: 0.0,
            max_dp_pa: 50_000.0,
        }
    }
}

impl PitotCalibration {
    pub fn validate(&self) -> Result<(), AirspeedCalError> {
        if !self.scale_factor.is_finite() || self.scale_factor <= 0.0 {
            return Err(AirspeedCalError::InvalidCalibration);
        }
        if !self.zero_offset_pa.is_finite() || !self.max_dp_pa.is_finite() || self.max_dp_pa <= 0.0
        {
            return Err(AirspeedCalError::InvalidCalibration);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirspeedEstimate {
    pub corrected_dp_pa: f64,
    pub ias_mps: f64,
    pub cas_mps: f64,
    pub tas_mps: f64,
    pub air_density_kg_m3: f64,
}

pub fn correct_differential_pressure_pa(
    raw_dp_pa: f64,
    cal: &PitotCalibration,
) -> Result<f64, AirspeedCalError> {
    cal.validate()?;
    if !raw_dp_pa.is_finite() || raw_dp_pa > cal.max_dp_pa {
        return Err(AirspeedCalError::InvalidPressure);
    }
    Ok((cal.scale_factor * (raw_dp_pa - cal.zero_offset_pa)).max(0.0))
}

pub fn dp_to_ias_mps(dp_pa: f64) -> Result<f64, AirspeedCalError> {
    if !dp_pa.is_finite() || dp_pa < 0.0 {
        return Err(AirspeedCalError::InvalidPressure);
    }
    Ok((2.0 * dp_pa / SEA_LEVEL_DENSITY_KG_M3).sqrt())
}

pub fn dp_to_cas_mps(corrected_dp_pa: f64) -> Result<f64, AirspeedCalError> {
    if !corrected_dp_pa.is_finite() || corrected_dp_pa < 0.0 {
        return Err(AirspeedCalError::InvalidPressure);
    }
    let ratio = (corrected_dp_pa / SEA_LEVEL_PRESSURE_PA + 1.0).powf(2.0 / 7.0) - 1.0;
    Ok(SEA_LEVEL_SPEED_OF_SOUND_MPS * (5.0 * ratio).sqrt())
}

fn validate_speed_and_density(
    speed_mps: f64,
    air_density_kg_m3: f64,
) -> Result<(), AirspeedCalError> {
    if !speed_mps.is_finite() || speed_mps < 0.0 {
        return Err(AirspeedCalError::InvalidSpeed);
    }
    if !air_density_kg_m3.is_finite() || air_density_kg_m3 <= 0.0 {
        return Err(AirspeedCalError::InvalidDensity);
    }
    Ok(())
}

pub fn cas_to_tas_mps(cas_mps: f64, air_density_kg_m3: f64) -> Result<f64, AirspeedCalError> {
    validate_speed_and_density(cas_mps, air_density_kg_m3)?;
    Ok(cas_mps * (SEA_LEVEL_DENSITY_KG_M3 / air_density_kg_m3).sqrt())
}

pub fn tas_to_cas_mps(tas_mps: f64, air_density_kg_m3: f64) -> Result<f64, AirspeedCalError> {
    validate_speed_and_density(tas_mps, air_density_kg_m3)?;
    Ok(tas_mps * (air_density_kg_m3 / SEA_LEVEL_DENSITY_KG_M3).sqrt())
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalibrationFit {
    pub scale_factor: f64,
    pub zero_offset_pa: f64,
    pub rmse_pa: f64,
    pub sample_count: usize,
}

pub fn estimate_zero_offset_pa(static_dp_samples: &[f64]) -> Result<f64, AirspeedCalError> {
    if static_dp_samples.is_empty() {
        return Err(AirspeedCalError::InsufficientSamples);
    }
    if static_dp_samples.iter().any(|s| !s.is_finite()) {
        return Err(AirspeedCalError::InvalidPressure);
    }
    Ok(static_dp_samples.iter().sum::<f64>() / static_dp_samples.len() as f64)
}

pub fn estimate_scale_and_offset(
    samples: &[(f64, f64)],
) -> Result<CalibrationFit, AirspeedCalError> {
    if samples.len() < 2 {
        return Err(AirspeedCalError::InsufficientSamples);
    }
    if samples
        .iter()
        .any(|(raw, ref_dp)| !raw.is_finite() || !ref_dp.is_finite() || *ref_dp < 0.0)
    {
        return Err(AirspeedCalError::InvalidPressure);
    }
    let n = samples.len() as f64;
    let mean_x = samples.iter().map(|(x, _)| *x).sum::<f64>() / n;
    let mean_y = samples.iter().map(|(_, y)| *y).sum::<f64>() / n;
    let sxx: f64 = samples.iter().map(|(x, _)| (x - mean_x).powi(2)).sum();
    let sxy: f64 = samples
        .iter()
        .map(|(x, y)| (x - mean_x) * (y - mean_y))
        .sum();
    if sxx <= 1e-12 {
        return Err(AirspeedCalError::DegenerateFit);
    }
    let scale_factor = sxy / sxx;
    if !scale_factor.is_finite() || scale_factor <= 0.0 {
        return Err(AirspeedCalError::DegenerateFit);
    }
    let zero_offset_pa = mean_x - mean_y / scale_factor;
    let mse = samples
        .iter()
        .map(|(x, y)| (scale_factor * (x - zero_offset_pa) - y).powi(2))
        .sum::<f64>()
        / n;
    Ok(CalibrationFit {
        scale_factor,
        zero_offset_pa,
        rmse_pa: mse.sqrt(),
        sample_count: samples.len(),
    })
}

#[derive(Debug, Clone)]
pub struct AirspeedCalibrator {
    calibration: PitotCalibration,
}

impl AirspeedCalibrator {
    pub fn new(calibration: PitotCalibration) -> Result<Self, AirspeedCalError> {
        calibration.validate()?;
        Ok(Self { calibration })
    }

    pub fn calibration(&self) -> PitotCalibration {
        self.calibration
    }

    pub fn calibrate_zero(&mut self, static_dp_samples: &[f64]) -> Result<f64, AirspeedCalError> {
        let offset = estimate_zero_offset_pa(static_dp_samples)?;
        self.calibration.zero_offset_pa = offset;
        Ok(offset)
    }

    pub fn apply_fit(
        &mut self,
        samples: &[(f64, f64)],
    ) -> Result<CalibrationFit, AirspeedCalError> {
        let fit = estimate_scale_and_offset(samples)?;
        self.calibration.scale_factor = fit.scale_factor;
        self.calibration.zero_offset_pa = fit.zero_offset_pa;
        Ok(fit)
    }

    pub fn estimate_with_density(
        &self,
        raw_dp_pa: f64,
        air_density_kg_m3: f64,
    ) -> Result<AirspeedEstimate, AirspeedCalError> {
        let corrected_dp_pa = correct_differential_pressure_pa(raw_dp_pa, &self.calibration)?;
        let ias_mps = dp_to_ias_mps(raw_dp_pa.max(0.0))?;
        let cas_mps = dp_to_cas_mps(corrected_dp_pa)?;
        let tas_mps = cas_to_tas_mps(cas_mps, air_density_kg_m3)?;
        Ok(AirspeedEstimate {
            corrected_dp_pa,
            ias_mps,
            cas_mps,
            tas_mps,
            air_density_kg_m3,
        })
    }

    pub fn estimate_at_altitude(
        &self,
        raw_dp_pa: f64,
        altitude_m: f64,
        isa_temp_offset_c: f64,
    ) -> Result<AirspeedEstimate, AirspeedCalError> {
        let rho = isa_air_density_kg_m3(altitude_m, isa_temp_offset_c)
            .map_err(|_| AirspeedCalError::InvalidDensity)?;
        self.estimate_with_density(raw_dp_pa, rho)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pitot_dp_to_ias_and_cas_low_speed_match() {
        let dp = 0.5 * SEA_LEVEL_DENSITY_KG_M3 * 25.0_f64.powi(2);
        let ias = dp_to_ias_mps(dp).unwrap();
        let cas = dp_to_cas_mps(dp).unwrap();
        assert!((ias - 25.0).abs() < 1e-6);
        assert!((cas - 25.0).abs() < 0.05);
    }

    #[test]
    fn cas_and_tas_round_trip_and_altitude_scaling() {
        let rho = isa_air_density_kg_m3(3_000.0, 0.0).unwrap();
        let tas = cas_to_tas_mps(30.0, rho).unwrap();
        assert!(tas > 30.0);
        let back = tas_to_cas_mps(tas, rho).unwrap();
        assert!((back - 30.0).abs() < 1e-9);
    }

    #[test]
    fn pressure_correction_clamps_negative_noise_and_guards_bounds() {
        let cal = PitotCalibration {
            scale_factor: 1.05,
            zero_offset_pa: 12.0,
            max_dp_pa: 5_000.0,
        };
        assert_eq!(correct_differential_pressure_pa(8.0, &cal).unwrap(), 0.0);
        assert!((correct_differential_pressure_pa(112.0, &cal).unwrap() - 105.0).abs() < 1e-9);
        assert_eq!(
            correct_differential_pressure_pa(5_500.0, &cal),
            Err(AirspeedCalError::InvalidPressure)
        );
    }

    #[test]
    fn invalid_calibration_and_density_are_rejected() {
        let bad = PitotCalibration {
            scale_factor: 0.0,
            ..PitotCalibration::default()
        };
        assert_eq!(bad.validate(), Err(AirspeedCalError::InvalidCalibration));
        assert_eq!(dp_to_ias_mps(-1.0), Err(AirspeedCalError::InvalidPressure));
        assert_eq!(
            cas_to_tas_mps(10.0, 0.0),
            Err(AirspeedCalError::InvalidDensity)
        );
    }

    #[test]
    fn zero_offset_and_least_squares_fit_recover_parameters() {
        let offset = estimate_zero_offset_pa(&[14.5, 15.5, 15.0]).unwrap();
        assert!((offset - 15.0).abs() < 1e-9);
        assert_eq!(
            estimate_zero_offset_pa(&[]),
            Err(AirspeedCalError::InsufficientSamples)
        );
        let true_scale = 1.08;
        let true_offset = 15.0;
        let samples: Vec<(f64, f64)> = [100.0, 400.0, 900.0, 1600.0]
            .iter()
            .map(|&ref_dp| (true_offset + ref_dp / true_scale, ref_dp))
            .collect();
        let fit = estimate_scale_and_offset(&samples).unwrap();
        assert!((fit.scale_factor - true_scale).abs() < 1e-9);
        assert!((fit.zero_offset_pa - true_offset).abs() < 1e-9);
        assert!(fit.rmse_pa < 1e-9);
        assert_eq!(
            estimate_scale_and_offset(&[(100.0, 50.0), (100.0, 60.0)]),
            Err(AirspeedCalError::DegenerateFit)
        );
    }

    #[test]
    fn calibrator_applies_fit_and_estimates_airspeed_at_altitude() {
        let mut cal = AirspeedCalibrator::new(PitotCalibration::default()).unwrap();
        let static_offset = cal.calibrate_zero(&[9.0, 11.0]).unwrap();
        assert!((static_offset - 10.0).abs() < 1e-9);
        let fit = cal
            .apply_fit(&[(110.0, 105.0), (510.0, 525.0), (1010.0, 1050.0)])
            .unwrap();
        assert!((fit.scale_factor - 1.05).abs() < 1e-9);
        let est = cal.estimate_at_altitude(510.0, 2_500.0, 0.0).unwrap();
        assert!((est.corrected_dp_pa - 525.0).abs() < 1e-6);
        assert!(est.tas_mps > est.cas_mps && est.cas_mps > 0.0);
        assert_eq!(
            cal.estimate_at_altitude(510.0, 50_000.0, 0.0),
            Err(AirspeedCalError::InvalidDensity)
        );
    }

    #[test]
    fn estimate_with_density_computes_ias_from_calibrated_pressure() {
        let mut cal = AirspeedCalibrator::new(PitotCalibration::default()).unwrap();
        cal.calibrate_zero(&[14.0, 16.0]).unwrap();

        let at_zero = cal
            .estimate_with_density(15.0, SEA_LEVEL_DENSITY_KG_M3)
            .unwrap();
        assert_eq!(at_zero.corrected_dp_pa, 0.0);
        assert_eq!(at_zero.ias_mps, 0.0);

        let below_zero = cal
            .estimate_with_density(10.0, SEA_LEVEL_DENSITY_KG_M3)
            .unwrap();
        assert_eq!(below_zero.ias_mps, 0.0);

        cal.apply_fit(&[(110.0, 105.0), (510.0, 525.0), (1010.0, 1050.0)])
            .unwrap();
        let scaled = cal
            .estimate_with_density(510.0, SEA_LEVEL_DENSITY_KG_M3)
            .unwrap();
        let expected_ias = dp_to_ias_mps(525.0).unwrap();
        assert!((scaled.ias_mps - expected_ias).abs() < 1e-9);
    }
}
