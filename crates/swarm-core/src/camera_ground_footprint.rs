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

pub fn compute_footprint(
    spec: &CameraSpec,
    params: &SurveyParams,
) -> Result<FootprintResult, CameraFootprintError> {
    validate_camera_spec(spec)?;
    validate_survey_params(params)?;
    let cos_tilt = params.tilt_deg.to_radians().cos();
    let slant_m = params.altitude_agl_m / cos_tilt;
    let footprint_width_m = slant_m * (spec.sensor_width_mm / spec.focal_length_mm);
    let footprint_height_m = slant_m * (spec.sensor_height_mm / spec.focal_length_mm) / cos_tilt;
    let gsd_w = (footprint_width_m * 100.0) / f64::from(spec.image_width_px);
    let gsd_h = (footprint_height_m * 100.0) / f64::from(spec.image_height_px);
    let gsd_cm_per_px = gsd_w.max(gsd_h);
    let trigger_interval_m = footprint_height_m * (1.0 - params.front_overlap);
    let line_spacing_m = footprint_width_m * (1.0 - params.side_overlap);
    Ok(FootprintResult {
        gsd_cm_per_px,
        footprint_width_m,
        footprint_height_m,
        trigger_interval_m,
        line_spacing_m,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_cam() -> CameraSpec {
        CameraSpec {
            focal_length_mm: 24.0,
            sensor_width_mm: 36.0,
            sensor_height_mm: 24.0,
            image_width_px: 6000,
            image_height_px: 4000,
        }
    }

    #[test]
    fn nadir_gsd_and_overlap_spacing() {
        let params = SurveyParams {
            altitude_agl_m: 100.0,
            tilt_deg: 0.0,
            front_overlap: 0.8,
            side_overlap: 0.7,
        };
        let res = compute_footprint(&sample_cam(), &params).unwrap();
        assert!((res.footprint_width_m - 150.0).abs() < 1e-6);
        assert!((res.footprint_height_m - 100.0).abs() < 1e-6);
        assert!((res.gsd_cm_per_px - 2.5).abs() < 1e-6);
        assert!((res.trigger_interval_m - 20.0).abs() < 1e-6);
        assert!((res.line_spacing_m - 45.0).abs() < 1e-6);
    }

    #[test]
    fn oblique_tilt_expands_footprint() {
        let nadir = SurveyParams {
            altitude_agl_m: 100.0,
            tilt_deg: 0.0,
            front_overlap: 0.7,
            side_overlap: 0.6,
        };
        let oblique = SurveyParams {
            tilt_deg: 30.0,
            ..nadir
        };
        let r0 = compute_footprint(&sample_cam(), &nadir).unwrap();
        let r1 = compute_footprint(&sample_cam(), &oblique).unwrap();
        assert!(r1.footprint_width_m > r0.footprint_width_m);
        assert!(r1.footprint_height_m > r0.footprint_height_m);
        assert!(r1.gsd_cm_per_px > r0.gsd_cm_per_px);
    }

    #[test]
    fn rejects_invalid_inputs() {
        let ok = SurveyParams {
            altitude_agl_m: 50.0,
            tilt_deg: 0.0,
            front_overlap: 0.7,
            side_overlap: 0.7,
        };
        assert_eq!(
            compute_footprint(
                &sample_cam(),
                &SurveyParams {
                    altitude_agl_m: f64::NAN,
                    ..ok
                }
            ),
            Err(CameraFootprintError::InvalidAltitude)
        );
        assert_eq!(
            compute_footprint(
                &sample_cam(),
                &SurveyParams {
                    tilt_deg: 85.0,
                    ..ok
                }
            ),
            Err(CameraFootprintError::InvalidTiltAngle)
        );
        assert_eq!(
            compute_footprint(
                &sample_cam(),
                &SurveyParams {
                    front_overlap: 1.0,
                    ..ok
                }
            ),
            Err(CameraFootprintError::InvalidOverlap)
        );
        assert_eq!(
            compute_footprint(
                &CameraSpec {
                    focal_length_mm: 0.0,
                    ..sample_cam()
                },
                &ok
            ),
            Err(CameraFootprintError::InvalidCameraSpec)
        );
    }
}
