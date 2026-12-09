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

use std::collections::BTreeMap;

pub fn downsample_voxel_grid(
    points: &[Point3D],
    config: VoxelConfig,
) -> Result<Vec<Point3D>, VoxelFilterError> {
    validate_config(config)?;
    let inv = 1.0 / config.voxel_size;
    let mut grid: BTreeMap<(i64, i64, i64), (f64, f64, f64, usize)> = BTreeMap::new();
    for p in points.iter().filter(|p| is_valid_point(p)) {
        let key = (
            (p.x * inv).floor() as i64,
            (p.y * inv).floor() as i64,
            (p.z * inv).floor() as i64,
        );
        let entry = grid.entry(key).or_insert((0.0, 0.0, 0.0, 0));
        entry.0 += p.x;
        entry.1 += p.y;
        entry.2 += p.z;
        entry.3 += 1;
    }
    Ok(grid
        .into_values()
        .map(|(sx, sy, sz, n)| {
            let denom = n as f64;
            Point3D { x: sx / denom, y: sy / denom, z: sz / denom }
        })
        .collect())
}
