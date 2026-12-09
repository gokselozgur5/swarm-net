use core::fmt;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraSpec {
    pub focal_length_mm: f64,
    pub sensor_width_mm: f64,
    pub sensor_height_mm: f64,
    pub image_width_px: u32,
    pub image_height_px: u32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurveyParams {
    pub altitude_agl_m: f64,
    pub tilt_deg: f64,
    pub front_overlap: f64,
    pub side_overlap: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FootprintResult {
    pub gsd_cm_per_px: f64,
    pub footprint_width_m: f64,
    pub footprint_height_m: f64,
    pub trigger_interval_m: f64,
    pub line_spacing_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraFootprintError {
    InvalidCameraSpec,
    InvalidAltitude,
    InvalidTiltAngle,
    InvalidOverlap,
}

impl fmt::Display for CameraFootprintError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidCameraSpec => write!(f, "invalid camera specification"),
            Self::InvalidAltitude => write!(f, "altitude must be finite and positive"),
            Self::InvalidTiltAngle => write!(f, "tilt angle must be finite in [0, 80] deg"),
            Self::InvalidOverlap => write!(f, "overlap must be finite in [0.0, 1.0)"),
        }
    }
}

pub fn validate_camera_spec(spec: &CameraSpec) -> Result<(), CameraFootprintError> {
    let valid_dims = spec.focal_length_mm.is_finite()
        && spec.focal_length_mm > 0.0
        && spec.sensor_width_mm.is_finite()
        && spec.sensor_width_mm > 0.0
        && spec.sensor_height_mm.is_finite()
        && spec.sensor_height_mm > 0.0
        && spec.image_width_px > 0
        && spec.image_height_px > 0;
    if !valid_dims {
        return Err(CameraFootprintError::InvalidCameraSpec);
    }
    Ok(())
}

pub fn validate_survey_params(params: &SurveyParams) -> Result<(), CameraFootprintError> {
    if !params.altitude_agl_m.is_finite() || params.altitude_agl_m <= 0.0 {
        return Err(CameraFootprintError::InvalidAltitude);
    }
    if !params.tilt_deg.is_finite() || !(0.0..=80.0).contains(&params.tilt_deg) {
        return Err(CameraFootprintError::InvalidTiltAngle);
    }
    let valid_ov = |v: f64| v.is_finite() && (0.0..1.0).contains(&v);
    if !valid_ov(params.front_overlap) || !valid_ov(params.side_overlap) {
        return Err(CameraFootprintError::InvalidOverlap);
    }
    Ok(())
}
