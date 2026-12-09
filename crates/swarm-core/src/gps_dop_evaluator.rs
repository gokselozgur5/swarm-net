/// Satellite line-of-sight angles in degrees.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SatGeometry {
    pub elevation_deg: f64,
    pub azimuth_deg: f64,
}

/// Dilution of precision metrics extracted from 4x4 normal-matrix inversion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DopMetrics {
    pub gdop: f64,
    pub pdop: f64,
    pub hdop: f64,
    pub vdop: f64,
}

/// Errors returned by GNSS DOP geometry evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DopError {
    InsufficientSatellites,
    NonFiniteInput,
    SingularGeometry,
}

/// Validates satellite count and finite angle inputs.
pub fn validate_satellites(sats: &[SatGeometry]) -> Result<(), DopError> {
    if sats.len() < 4 {
        return Err(DopError::InsufficientSatellites);
    }
    for s in sats {
        if !s.elevation_deg.is_finite() || !s.azimuth_deg.is_finite() {
            return Err(DopError::NonFiniteInput);
        }
    }
    Ok(())
}

/// Evaluates GDOP, PDOP, HDOP, and VDOP from satellite elevation/azimuth angles.
pub fn evaluate_dop(sats: &[SatGeometry]) -> Result<DopMetrics, DopError> {
    validate_satellites(sats)?;
    let mut n = [[0.0_f64; 4]; 4];
    for s in sats {
        let el = s.elevation_deg.to_radians();
        let az = s.azimuth_deg.to_radians();
        let row = [el.cos() * az.sin(), el.cos() * az.cos(), el.sin(), 1.0];
        for i in 0..4 {
            for j in 0..4 {
                n[i][j] += row[i] * row[j];
            }
        }
    }
    let inv = invert_4x4(n).ok_or(DopError::SingularGeometry)?;
    Ok(DopMetrics {
        gdop: (inv[0][0] + inv[1][1] + inv[2][2] + inv[3][3])
            .max(0.0)
            .sqrt(),
        pdop: (inv[0][0] + inv[1][1] + inv[2][2]).max(0.0).sqrt(),
        hdop: (inv[0][0] + inv[1][1]).max(0.0).sqrt(),
        vdop: inv[2][2].max(0.0).sqrt(),
    })
}

fn invert_4x4(mut a: [[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
    let mut inv = [[0.0; 4]; 4];
    for i in 0..4 {
        inv[i][i] = 1.0;
    }
    for col in 0..4 {
        let mut piv = col;
        for r in (col + 1)..4 {
            if a[r][col].abs() > a[piv][col].abs() {
                piv = r;
            }
        }
        if a[piv][col].abs() < 1e-12 {
            return None;
        }
        a.swap(col, piv);
        inv.swap(col, piv);
        let diag = a[col][col];
        for j in 0..4 {
            a[col][j] /= diag;
            inv[col][j] /= diag;
        }
        for r in 0..4 {
            if r != col {
                let f = a[r][col];
                for j in 0..4 {
                    a[r][j] -= f * a[col][j];
                    inv[r][j] -= f * inv[col][j];
                }
            }
        }
    }
    Some(inv)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_fewer_than_four_satellites() {
        let sats = [SatGeometry {
            elevation_deg: 45.0,
            azimuth_deg: 0.0,
        }; 3];
        assert_eq!(evaluate_dop(&sats), Err(DopError::InsufficientSatellites));
    }

    #[test]
    fn rejects_non_finite_angles() {
        let mut sats = [SatGeometry {
            elevation_deg: 30.0,
            azimuth_deg: 0.0,
        }; 4];
        sats[2].azimuth_deg = f64::NAN;
        assert_eq!(evaluate_dop(&sats), Err(DopError::NonFiniteInput));
    }

    #[test]
    fn rejects_singular_constellation() {
        let sats = [SatGeometry {
            elevation_deg: 45.0,
            azimuth_deg: 90.0,
        }; 4];
        assert_eq!(evaluate_dop(&sats), Err(DopError::SingularGeometry));
    }

    #[test]
    fn computes_valid_dop_hierarchy() {
        let sats = [
            SatGeometry {
                elevation_deg: 90.0,
                azimuth_deg: 0.0,
            },
            SatGeometry {
                elevation_deg: 15.0,
                azimuth_deg: 0.0,
            },
            SatGeometry {
                elevation_deg: 15.0,
                azimuth_deg: 120.0,
            },
            SatGeometry {
                elevation_deg: 15.0,
                azimuth_deg: 240.0,
            },
        ];
        let dop = evaluate_dop(&sats).unwrap();
        assert!(dop.gdop > dop.pdop && dop.pdop > dop.hdop);
        let p2 = dop.hdop * dop.hdop + dop.vdop * dop.vdop;
        assert!((dop.pdop * dop.pdop - p2).abs() < 1e-12);
    }
}
