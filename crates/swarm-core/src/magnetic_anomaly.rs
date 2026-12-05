//! In-flight magnetic anomaly detection and heading fallback primitives.

use std::f64::consts::FRAC_PI_2;
use crate::vec3::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagneticAnomalyError {
    InvalidConfig(&'static str),
    InvalidReference,
    NonFiniteSample,
    NonIncreasingTimestamp,
    ZeroFieldVector,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeadingSource { Magnetometer, GyroDeadReckoning, GnssCourse, SunCompass }

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DetectorStatus { Nominal, Suspect, Rejected }

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagneticReference {
    pub expected_norm: f64,
    pub expected_inclination_rad: f64,
}

impl MagneticReference {
    pub fn from_ned(north: f64, east: f64, down: f64) -> Result<Self, MagneticAnomalyError> {
        if !north.is_finite() || !east.is_finite() || !down.is_finite() {
            return Err(MagneticAnomalyError::InvalidReference);
        }
        let horiz = north.hypot(east);
        let norm = horiz.hypot(down);
        if norm <= 1e-12 { return Err(MagneticAnomalyError::ZeroFieldVector); }
        Ok(Self { expected_norm: norm, expected_inclination_rad: down.atan2(horiz) })
    }

    pub fn validate(&self) -> Result<(), MagneticAnomalyError> {
        if !self.expected_norm.is_finite() || self.expected_norm <= 0.0
            || !self.expected_inclination_rad.is_finite()
            || !(-FRAC_PI_2..=FRAC_PI_2).contains(&self.expected_inclination_rad) {
            return Err(MagneticAnomalyError::InvalidReference);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnomalyConfig {
    pub norm_rel_tol: f64,
    pub inclination_tol_rad: f64,
    pub reject_streak: u32,
    pub recover_streak: u32,
    pub min_reject_hold_sec: f64,
    pub fallback_source: HeadingSource,
}

impl Default for AnomalyConfig {
    fn default() -> Self {
        Self {
            norm_rel_tol: 0.15,
            inclination_tol_rad: 12.0_f64.to_radians(),
            reject_streak: 3,
            recover_streak: 8,
            min_reject_hold_sec: 2.0,
            fallback_source: HeadingSource::GyroDeadReckoning,
        }
    }
}

impl AnomalyConfig {
    pub fn validate(&self) -> Result<(), MagneticAnomalyError> {
        if !self.norm_rel_tol.is_finite() || self.norm_rel_tol <= 0.0 {
            return Err(MagneticAnomalyError::InvalidConfig("norm_rel_tol must be > 0"));
        }
        if !self.inclination_tol_rad.is_finite() || self.inclination_tol_rad <= 0.0 || self.inclination_tol_rad > FRAC_PI_2 {
            return Err(MagneticAnomalyError::InvalidConfig("inclination_tol_rad out of range"));
        }
        if self.reject_streak == 0 || self.recover_streak == 0 {
            return Err(MagneticAnomalyError::InvalidConfig("streaks must be >= 1"));
        }
        if !self.min_reject_hold_sec.is_finite() || self.min_reject_hold_sec < 0.0 {
            return Err(MagneticAnomalyError::InvalidConfig("min_reject_hold_sec must be >= 0"));
        }
        if self.fallback_source == HeadingSource::Magnetometer {
            return Err(MagneticAnomalyError::InvalidConfig("fallback_source cannot be Magnetometer"));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagSample {
    pub mag_body: Vec3,
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub timestamp_sec: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnomalyResiduals {
    pub measured_norm: f64,
    pub norm_residual_rel: f64,
    pub measured_inclination_rad: f64,
    pub inclination_residual_rad: f64,
    pub is_anomalous: bool,
}

pub fn compute_inclination_rad(mag_body: Vec3, roll_rad: f64, pitch_rad: f64) -> Result<f64, MagneticAnomalyError> {
    if ![mag_body.x, mag_body.y, mag_body.z, roll_rad, pitch_rad].iter().all(|v| v.is_finite()) {
        return Err(MagneticAnomalyError::NonFiniteSample);
    }
    if mag_body.norm() <= 1e-12 {
        return Err(MagneticAnomalyError::ZeroFieldVector);
    }
    let (sr, cr) = roll_rad.sin_cos();
    let (sp, cp) = pitch_rad.sin_cos();
    let xh = mag_body.x * cp + mag_body.y * sr * sp + mag_body.z * cr * sp;
    let yh = mag_body.y * cr - mag_body.z * sr;
    let zh = -mag_body.x * sp + mag_body.y * sr * cp + mag_body.z * cr * cp;
    Ok(zh.atan2(xh.hypot(yh)))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnomalyAssessment {
    pub status: DetectorStatus,
    pub mag_rejected: bool,
    pub heading_fallback_active: bool,
    pub heading_source: HeadingSource,
    pub residuals: AnomalyResiduals,
    pub anomaly_streak: u32,
    pub clean_streak: u32,
    pub rejection_events: u64,
}

pub fn evaluate_residuals(
    sample: &MagSample,
    reference: &MagneticReference,
    config: &AnomalyConfig,
) -> Result<AnomalyResiduals, MagneticAnomalyError> {
    reference.validate()?;
    config.validate()?;
    if !sample.timestamp_sec.is_finite() {
        return Err(MagneticAnomalyError::NonFiniteSample);
    }
    let measured_inclination_rad = compute_inclination_rad(sample.mag_body, sample.roll_rad, sample.pitch_rad)?;
    let measured_norm = sample.mag_body.norm();
    let norm_residual_rel = (measured_norm - reference.expected_norm).abs() / reference.expected_norm;
    let inclination_residual_rad = (measured_inclination_rad - reference.expected_inclination_rad).abs();
    let is_anomalous = norm_residual_rel > config.norm_rel_tol || inclination_residual_rad > config.inclination_tol_rad;
    Ok(AnomalyResiduals {
        measured_norm,
        norm_residual_rel,
        measured_inclination_rad,
        inclination_residual_rad,
        is_anomalous,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct MagneticAnomalyDetector {
    reference: MagneticReference,
    config: AnomalyConfig,
    rejected: bool,
    anomaly_streak: u32,
    clean_streak: u32,
    rejected_since_sec: Option<f64>,
    last_timestamp_sec: Option<f64>,
    rejection_events: u64,
}

impl MagneticAnomalyDetector {
    pub fn new(reference: MagneticReference, config: AnomalyConfig) -> Result<Self, MagneticAnomalyError> {
        reference.validate()?;
        config.validate()?;
        Ok(Self {
            reference, config, rejected: false, anomaly_streak: 0, clean_streak: 0,
            rejected_since_sec: None, last_timestamp_sec: None, rejection_events: 0,
        })
    }

    pub fn set_reference(&mut self, reference: MagneticReference) -> Result<(), MagneticAnomalyError> {
        reference.validate()?;
        self.reference = reference;
        Ok(())
    }

    pub fn is_rejected(&self) -> bool { self.rejected }

    pub fn heading_source(&self) -> HeadingSource {
        if self.rejected { self.config.fallback_source } else { HeadingSource::Magnetometer }
    }

    pub fn reset(&mut self) {
        self.rejected = false;
        self.anomaly_streak = 0;
        self.clean_streak = 0;
        self.rejected_since_sec = None;
        self.last_timestamp_sec = None;
    }

    pub fn update(&mut self, sample: &MagSample) -> Result<AnomalyAssessment, MagneticAnomalyError> {
        let residuals = evaluate_residuals(sample, &self.reference, &self.config)?;
        if self.last_timestamp_sec.is_some_and(|prev| sample.timestamp_sec < prev) {
            return Err(MagneticAnomalyError::NonIncreasingTimestamp);
        }
        self.last_timestamp_sec = Some(sample.timestamp_sec);
        if residuals.is_anomalous {
            self.clean_streak = 0;
            self.anomaly_streak = self.anomaly_streak.saturating_add(1);
            if !self.rejected && self.anomaly_streak >= self.config.reject_streak {
                self.rejected = true;
                self.rejected_since_sec = Some(sample.timestamp_sec);
                self.rejection_events = self.rejection_events.saturating_add(1);
            }
        } else {
            self.anomaly_streak = 0;
            self.clean_streak = self.clean_streak.saturating_add(1);
            let held = self.rejected_since_sec
                .is_some_and(|t0| sample.timestamp_sec - t0 >= self.config.min_reject_hold_sec);
            if self.rejected && held && self.clean_streak >= self.config.recover_streak {
                self.rejected = false;
                self.rejected_since_sec = None;
            }
        }
        let status = if self.rejected {
            DetectorStatus::Rejected
        } else if self.anomaly_streak > 0 {
            DetectorStatus::Suspect
        } else {
            DetectorStatus::Nominal
        };
        Ok(AnomalyAssessment {
            status,
            mag_rejected: self.rejected,
            heading_fallback_active: self.rejected,
            heading_source: self.heading_source(),
            residuals,
            anomaly_streak: self.anomaly_streak,
            clean_streak: self.clean_streak,
            rejection_events: self.rejection_events,
        })
    }
}
