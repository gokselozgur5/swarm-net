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
