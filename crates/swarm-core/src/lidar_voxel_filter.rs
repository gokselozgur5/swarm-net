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
            Point3D {
                x: sx / denom,
                y: sy / denom,
                z: sz / denom,
            }
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_voxel_size() {
        let pts = [Point3D {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }];
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let err = downsample_voxel_grid(&pts, VoxelConfig { voxel_size: bad }).unwrap_err();
            assert_eq!(err, VoxelFilterError::InvalidVoxelSize);
        }
    }

    #[test]
    fn downsamples_centroids_and_filters_non_finite() {
        let pts = [
            Point3D {
                x: 0.1,
                y: 0.2,
                z: 0.3,
            },
            Point3D {
                x: 0.3,
                y: 0.4,
                z: 0.5,
            },
            Point3D {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
            Point3D {
                x: 1.5,
                y: 1.5,
                z: f64::INFINITY,
            },
            Point3D {
                x: 1.2,
                y: 1.4,
                z: 1.6,
            },
        ];
        let out = downsample_voxel_grid(&pts, VoxelConfig { voxel_size: 1.0 }).unwrap();
        assert_eq!(out.len(), 2);
        assert!((out[0].x - 0.2).abs() < 1e-12);
        assert!((out[0].y - 0.3).abs() < 1e-12);
        assert!((out[0].z - 0.4).abs() < 1e-12);
        assert_eq!(
            out[1],
            Point3D {
                x: 1.2,
                y: 1.4,
                z: 1.6
            }
        );
    }

    #[test]
    fn empty_input_returns_empty() {
        let out = downsample_voxel_grid(&[], VoxelConfig { voxel_size: 0.5 }).unwrap();
        assert!(out.is_empty());
    }
}
