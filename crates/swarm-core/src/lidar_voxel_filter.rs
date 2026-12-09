#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3D {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoxelConfig {
    pub voxel_size: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VoxelFilterError {
    InvalidVoxelSize,
}

pub fn validate_config(config: VoxelConfig) -> Result<(), VoxelFilterError> {
    if !config.voxel_size.is_finite() || config.voxel_size <= 0.0 {
        return Err(VoxelFilterError::InvalidVoxelSize);
    }
    Ok(())
}

pub fn is_valid_point(p: &Point3D) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}
