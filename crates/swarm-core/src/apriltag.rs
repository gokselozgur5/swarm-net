//! AprilTag fiducial marker detection and pose estimation primitives.

/// Supported AprilTag marker families.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TagFamily {
    Tag16h5,
    Tag25h9,
    Tag36h11,
}

/// Errors returned during AprilTag validation or pose estimation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AprilTagError {
    InvalidIntrinsics,
    InvalidTagSize,
    DegenerateQuad,
    InvalidHammingDistance,
}

/// Pinhole camera intrinsic parameters in pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraIntrinsics {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

/// Detected 2D AprilTag quad in image pixel coordinates.
#[derive(Debug, Clone, PartialEq)]
pub struct TagDetection {
    pub id: u32,
    pub family: TagFamily,
    pub hamming: u8,
    pub corners: [[f64; 2]; 4],
}

/// Estimated 3D pose of a tag relative to the camera frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TagPose {
    pub translation: [f64; 3],
    pub yaw_rad: f64,
    pub reprojection_error_px: f64,
}

/// Estimate 3D camera-frame pose from a detected planar AprilTag quad.
pub fn estimate_tag_pose(
    detection: &TagDetection,
    tag_size_m: f64,
    intrinsics: CameraIntrinsics,
    max_hamming: u8,
) -> Result<TagPose, AprilTagError> {
    if !intrinsics.fx.is_finite()
        || intrinsics.fx <= 0.0
        || !intrinsics.fy.is_finite()
        || intrinsics.fy <= 0.0
        || !intrinsics.cx.is_finite()
        || !intrinsics.cy.is_finite()
    {
        return Err(AprilTagError::InvalidIntrinsics);
    }
    if !tag_size_m.is_finite() || tag_size_m <= 0.0 {
        return Err(AprilTagError::InvalidTagSize);
    }
    if detection.hamming > max_hamming {
        return Err(AprilTagError::InvalidHammingDistance);
    }
    let c = &detection.corners;
    if c.iter().flatten().any(|v| !v.is_finite()) {
        return Err(AprilTagError::DegenerateQuad);
    }
    let top_w = ((c[1][0] - c[0][0]).powi(2) + (c[1][1] - c[0][1]).powi(2)).sqrt();
    let bot_w = ((c[2][0] - c[3][0]).powi(2) + (c[2][1] - c[3][1]).powi(2)).sqrt();
    let mean_px = 0.5 * (top_w + bot_w);
    if !mean_px.is_finite() || mean_px <= 1e-6 {
        return Err(AprilTagError::DegenerateQuad);
    }
    let z = intrinsics.fx * tag_size_m / mean_px;
    let u_center = 0.25 * (c[0][0] + c[1][0] + c[2][0] + c[3][0]);
    let v_center = 0.25 * (c[0][1] + c[1][1] + c[2][1] + c[3][1]);
    let x = (u_center - intrinsics.cx) * z / intrinsics.fx;
    let y = (v_center - intrinsics.cy) * z / intrinsics.fy;
    let yaw_rad = (c[1][1] - c[0][1]).atan2(c[1][0] - c[0][0]);
    let reprojection_error_px = (top_w - bot_w).abs() * 0.5;
    Ok(TagPose {
        translation: [x, y, z],
        yaw_rad,
        reprojection_error_px,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_intrinsics() -> CameraIntrinsics {
        CameraIntrinsics {
            fx: 600.0,
            fy: 600.0,
            cx: 320.0,
            cy: 240.0,
        }
    }

    #[test]
    fn centered_tag_estimates_depth_and_zero_offset() {
        let det = TagDetection {
            id: 7,
            family: TagFamily::Tag36h11,
            hamming: 0,
            corners: [
                [290.0, 210.0],
                [350.0, 210.0],
                [350.0, 270.0],
                [290.0, 270.0],
            ],
        };
        let pose = estimate_tag_pose(&det, 0.2, sample_intrinsics(), 1).unwrap();
        assert!((pose.translation[0]).abs() < 1e-6);
        assert!((pose.translation[1]).abs() < 1e-6);
        assert!((pose.translation[2] - 2.0).abs() < 1e-6);
        assert!((pose.yaw_rad).abs() < 1e-6);
        assert!((pose.reprojection_error_px).abs() < 1e-6);
    }

    #[test]
    fn rejects_high_hamming_and_degenerate_quad() {
        let mut det = TagDetection {
            id: 1,
            family: TagFamily::Tag16h5,
            hamming: 2,
            corners: [[10.0, 10.0]; 4],
        };
        assert_eq!(
            estimate_tag_pose(&det, 0.2, sample_intrinsics(), 1),
            Err(AprilTagError::InvalidHammingDistance)
        );
        det.hamming = 0;
        assert_eq!(
            estimate_tag_pose(&det, 0.2, sample_intrinsics(), 1),
            Err(AprilTagError::DegenerateQuad)
        );
    }

    #[test]
    fn rejects_non_finite_inputs() {
        let valid_det = TagDetection {
            id: 7,
            family: TagFamily::Tag36h11,
            hamming: 0,
            corners: [
                [290.0, 210.0],
                [350.0, 210.0],
                [350.0, 270.0],
                [290.0, 270.0],
            ],
        };
        let mut bad_intrinsics = sample_intrinsics();
        bad_intrinsics.fx = f64::NAN;
        assert_eq!(
            estimate_tag_pose(&valid_det, 0.2, bad_intrinsics, 1),
            Err(AprilTagError::InvalidIntrinsics)
        );
        assert_eq!(
            estimate_tag_pose(&valid_det, f64::INFINITY, sample_intrinsics(), 1),
            Err(AprilTagError::InvalidTagSize)
        );
        let mut bad_det = valid_det;
        bad_det.corners[0][0] = f64::NAN;
        assert_eq!(
            estimate_tag_pose(&bad_det, 0.2, sample_intrinsics(), 1),
            Err(AprilTagError::DegenerateQuad)
        );
    }
}
