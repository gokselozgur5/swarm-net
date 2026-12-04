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
    if intrinsics.fx <= 0.0 || intrinsics.fy <= 0.0 {
        return Err(AprilTagError::InvalidIntrinsics);
    }
    if tag_size_m <= 0.0 {
        return Err(AprilTagError::InvalidTagSize);
    }
    if detection.hamming > max_hamming {
        return Err(AprilTagError::InvalidHammingDistance);
    }
    let c = &detection.corners;
    let top_w = ((c[1][0] - c[0][0]).powi(2) + (c[1][1] - c[0][1]).powi(2)).sqrt();
    let bot_w = ((c[2][0] - c[3][0]).powi(2) + (c[2][1] - c[3][1]).powi(2)).sqrt();
    let mean_px = 0.5 * (top_w + bot_w);
    if mean_px <= 1e-6 {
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
