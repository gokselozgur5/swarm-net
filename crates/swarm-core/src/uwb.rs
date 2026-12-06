//! UWB (Ultra-Wideband) ranging and multilateration primitives.

use crate::vec3::Vec3;

/// Known UWB anchor position in 3D space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UwbAnchor {
    pub id: u32,
    pub position: Vec3,
}

/// Single UWB range measurement from an anchor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UwbMeasurement {
    pub anchor_id: u32,
    pub distance_m: f64,
    pub rssi_dbm: f64,
}

/// Errors returned by UWB localization solvers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UwbError {
    InsufficientAnchors,
    InvalidDistance,
    SingularGeometry,
    DidNotConverge,
}

/// Estimate 2D position `(x, y, z_mean)` from at least 3 UWB anchor ranges.
pub fn trilaterate_2d(
    anchors: &[UwbAnchor],
    measurements: &[UwbMeasurement],
) -> Result<Vec3, UwbError> {
    let mut pairs: Vec<(Vec3, f64)> = Vec::new();
    for m in measurements {
        if !m.distance_m.is_finite() || m.distance_m < 0.0 {
            return Err(UwbError::InvalidDistance);
        }
        if let Some(a) = anchors.iter().find(|a| a.id == m.anchor_id) {
            pairs.push((a.position, m.distance_m));
        }
    }
    if pairs.len() < 3 {
        return Err(UwbError::InsufficientAnchors);
    }
    let (p0, r0) = pairs[0];
    let (mut ata00, mut ata01, mut ata11) = (0.0, 0.0, 0.0);
    let (mut atb0, mut atb1) = (0.0, 0.0);
    for &(pi, ri) in &pairs[1..] {
        let ax = 2.0 * (pi.x - p0.x);
        let ay = 2.0 * (pi.y - p0.y);
        let bi = (r0 * r0 - ri * ri) - (p0.x * p0.x - pi.x * pi.x) - (p0.y * p0.y - pi.y * pi.y);
        ata00 += ax * ax;
        ata01 += ax * ay;
        ata11 += ay * ay;
        atb0 += ax * bi;
        atb1 += ay * bi;
    }
    let det = ata00 * ata11 - ata01 * ata01;
    if det.abs() < 1e-9 {
        return Err(UwbError::SingularGeometry);
    }
    let x = (ata11 * atb0 - ata01 * atb1) / det;
    let y = (ata00 * atb1 - ata01 * atb0) / det;
    let z = pairs.iter().map(|(p, _)| p.z).sum::<f64>() / pairs.len() as f64;
    Ok(Vec3::new(x, y, z))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_anchors() -> Vec<UwbAnchor> {
        vec![
            UwbAnchor {
                id: 1,
                position: Vec3::new(0.0, 0.0, 2.0),
            },
            UwbAnchor {
                id: 2,
                position: Vec3::new(10.0, 0.0, 2.0),
            },
            UwbAnchor {
                id: 3,
                position: Vec3::new(0.0, 10.0, 2.0),
            },
        ]
    }

    #[test]
    fn test_trilaterate_2d_exact() {
        let anchors = sample_anchors();
        let target = Vec3::new(3.0, 4.0, 2.0);
        let meas: Vec<UwbMeasurement> = anchors
            .iter()
            .map(|a| UwbMeasurement {
                anchor_id: a.id,
                distance_m: ((target.x - a.position.x).powi(2) + (target.y - a.position.y).powi(2))
                    .sqrt(),
                rssi_dbm: -60.0,
            })
            .collect();
        let est = trilaterate_2d(&anchors, &meas).unwrap();
        assert!((est.x - 3.0).abs() < 1e-6);
        assert!((est.y - 4.0).abs() < 1e-6);
    }

    #[test]
    fn test_trilaterate_2d_errors() {
        let anchors = sample_anchors();
        let short = vec![UwbMeasurement {
            anchor_id: 1,
            distance_m: 5.0,
            rssi_dbm: -60.0,
        }];
        assert_eq!(
            trilaterate_2d(&anchors, &short),
            Err(UwbError::InsufficientAnchors)
        );

        let neg = vec![UwbMeasurement {
            anchor_id: 1,
            distance_m: -1.0,
            rssi_dbm: -60.0,
        }];
        assert_eq!(
            trilaterate_2d(&anchors, &neg),
            Err(UwbError::InvalidDistance)
        );
    }
}
