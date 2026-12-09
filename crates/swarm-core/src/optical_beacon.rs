//! RF-silent optical strobe ID decoder and bearing triangulation localizer.

use crate::vec3::Vec3;

/// Optical spectrum band used by the beacon emitter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpticalBand {
    Infrared850nm,
    Infrared940nm,
    VisibleRed,
    VisibleGreen,
}

/// Errors returned by optical strobe decoding and bearing triangulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpticalBeaconError {
    InvalidConfig,
    InvalidStrobeSequence,
    PreambleMismatch,
    ChecksumMismatch,
    InsufficientBearings,
    InvalidBearing,
    SingularGeometry,
}

/// Configuration for optical strobe pulse decoding and encoding.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrobeConfig {
    pub slot_duration_ms: f64,
    pub tolerance_ratio: f64,
    pub min_contrast: f64,
    pub preamble: u8,
}

impl Default for StrobeConfig {
    fn default() -> Self {
        Self {
            slot_duration_ms: 10.0,
            tolerance_ratio: 0.25,
            min_contrast: 0.35,
            preamble: 0xA,
        }
    }
}

impl StrobeConfig {
    /// Validates timing, tolerance, contrast, and 4-bit preamble bounds.
    pub fn validate(&self) -> Result<(), OpticalBeaconError> {
        let valid_slot = self.slot_duration_ms.is_finite() && self.slot_duration_ms > 0.0;
        let valid_tol =
            self.tolerance_ratio.is_finite() && (0.0..=0.45).contains(&self.tolerance_ratio);
        let valid_con = self.min_contrast.is_finite() && (0.0..=1.0).contains(&self.min_contrast);
        if !valid_slot || !valid_tol || !valid_con || self.preamble > 0x0F {
            return Err(OpticalBeaconError::InvalidConfig);
        }
        Ok(())
    }
}

/// Single observed optical pulse segment (lit or dark interval).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrobePulse {
    pub duration_ms: f64,
    pub is_lit: bool,
    pub intensity: f64,
}

/// Decoded optical beacon identity and link quality payload.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeaconPayload {
    pub beacon_id: u16,
    pub flags: u8,
    pub band: OpticalBand,
    pub signal_strength: f64,
}

/// Computes a 4-bit CRC over the 16-bit beacon ID and 4-bit flags.
pub fn compute_strobe_crc4(beacon_id: u16, flags: u8) -> u8 {
    let payload = ((beacon_id as u32) << 4) | ((flags & 0x0F) as u32);
    let mut crc = 0x0F_u8;
    for shift in (0..20).rev() {
        let bit = ((payload >> shift) & 1) as u8;
        let msb = (crc >> 3) & 1;
        crc = ((crc << 1) & 0x0F) ^ if msb ^ bit != 0 { 0x03 } else { 0 };
    }
    crc & 0x0F
}

/// Encodes beacon ID and 4-bit flags into RLE optical strobe pulses.
pub fn encode_strobe_pulses(
    beacon_id: u16,
    flags: u8,
    cfg: &StrobeConfig,
) -> Result<Vec<StrobePulse>, OpticalBeaconError> {
    cfg.validate()?;
    if flags > 0x0F {
        return Err(OpticalBeaconError::InvalidConfig);
    }
    let crc = compute_strobe_crc4(beacon_id, flags) as u32;
    let frame =
        ((cfg.preamble as u32) << 24) | ((beacon_id as u32) << 8) | ((flags as u32) << 4) | crc;
    let mut pulses: Vec<StrobePulse> = Vec::new();
    for shift in (0..28).rev() {
        let bit = ((frame >> shift) & 1) == 1;
        if let Some(last) = pulses.last_mut().filter(|p| p.is_lit == bit) {
            last.duration_ms += cfg.slot_duration_ms;
        } else {
            let intensity = if bit { 1.0 } else { 0.0 };
            pulses.push(StrobePulse {
                duration_ms: cfg.slot_duration_ms,
                is_lit: bit,
                intensity,
            });
        }
    }
    Ok(pulses)
}

/// Decodes an RLE sequence of optical strobe pulses into a validated beacon payload.
pub fn decode_strobe_pulses(
    pulses: &[StrobePulse],
    band: OpticalBand,
    cfg: &StrobeConfig,
) -> Result<BeaconPayload, OpticalBeaconError> {
    cfg.validate()?;
    if pulses.is_empty() {
        return Err(OpticalBeaconError::InvalidStrobeSequence);
    }
    let (mut bits, mut lit_sum, mut lit_count) = (Vec::with_capacity(28), 0.0, 0_usize);
    for p in pulses {
        if !p.duration_ms.is_finite() || p.duration_ms <= 0.0 || !p.intensity.is_finite() {
            return Err(OpticalBeaconError::InvalidStrobeSequence);
        }
        if p.is_lit {
            if p.intensity < cfg.min_contrast {
                return Err(OpticalBeaconError::InvalidStrobeSequence);
            }
            lit_sum += p.intensity;
            lit_count += 1;
        }
        let ratio = p.duration_ms / cfg.slot_duration_ms;
        let slots = ratio.round();
        if slots < 1.0
            || slots > (28 - bits.len()) as f64
            || (ratio - slots).abs() > cfg.tolerance_ratio
        {
            return Err(OpticalBeaconError::InvalidStrobeSequence);
        }
        bits.extend(std::iter::repeat(p.is_lit).take(slots as usize));
    }
    if bits.len() != 28 || lit_count == 0 {
        return Err(OpticalBeaconError::InvalidStrobeSequence);
    }
    let frame = bits.iter().fold(0_u32, |acc, &b| (acc << 1) | u32::from(b));
    if ((frame >> 24) & 0x0F) as u8 != cfg.preamble {
        return Err(OpticalBeaconError::PreambleMismatch);
    }
    let (beacon_id, flags, rx_crc) = (
        ((frame >> 8) & 0xFFFF) as u16,
        ((frame >> 4) & 0x0F) as u8,
        (frame & 0x0F) as u8,
    );
    if compute_strobe_crc4(beacon_id, flags) != rx_crc {
        return Err(OpticalBeaconError::ChecksumMismatch);
    }
    Ok(BeaconPayload {
        beacon_id,
        flags,
        band,
        signal_strength: (lit_sum / lit_count as f64).clamp(0.0, 1.0),
    })
}

/// Line-of-sight bearing observation from an optical receiver node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BearingObservation {
    pub observer_id: u32,
    pub observer_pos: Vec3,
    pub azimuth_rad: f64,
    pub elevation_rad: f64,
    pub snr_db: f64,
    pub band: OpticalBand,
}

/// Configuration for multi-observer optical bearing triangulation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriangulationConfig {
    pub min_angular_sep_rad: f64,
    pub max_rms_angle_rad: f64,
    pub min_snr_db: f64,
    pub regularization: f64,
}

impl Default for TriangulationConfig {
    fn default() -> Self {
        Self {
            min_angular_sep_rad: 0.05,
            max_rms_angle_rad: 0.15,
            min_snr_db: 3.0,
            regularization: 1e-6,
        }
    }
}

impl TriangulationConfig {
    /// Validates minimum ray separation, error threshold, and regularization.
    pub fn validate(&self) -> Result<(), OpticalBeaconError> {
        let half_pi = std::f64::consts::FRAC_PI_2;
        let sep_ok = self.min_angular_sep_rad.is_finite()
            && (0.0..=half_pi).contains(&self.min_angular_sep_rad);
        let rms_ok = self.max_rms_angle_rad.is_finite() && self.max_rms_angle_rad > 0.0;
        let reg_ok = self.min_snr_db.is_finite()
            && self.regularization.is_finite()
            && self.regularization >= 0.0;
        if !sep_ok || !rms_ok || !reg_ok {
            return Err(OpticalBeaconError::InvalidConfig);
        }
        Ok(())
    }
}

/// Triangulated 3D optical beacon position and geometric quality metrics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriangulatedBeacon {
    pub position: Vec3,
    pub rms_angular_error_rad: f64,
    pub gdop: f64,
    pub confidence: f64,
    pub used_observers: usize,
}

/// Converts azimuth and elevation angles (rad) to an ENU unit ray vector.
pub fn bearing_to_unit_dir(
    azimuth_rad: f64,
    elevation_rad: f64,
) -> Result<Vec3, OpticalBeaconError> {
    let half_pi = std::f64::consts::FRAC_PI_2;
    if !azimuth_rad.is_finite()
        || !elevation_rad.is_finite()
        || elevation_rad.abs() > half_pi + 1e-9
    {
        return Err(OpticalBeaconError::InvalidBearing);
    }
    let ce = elevation_rad.clamp(-half_pi, half_pi).cos();
    Ok(Vec3::new(
        ce * azimuth_rad.cos(),
        ce * azimuth_rad.sin(),
        elevation_rad.clamp(-half_pi, half_pi).sin(),
    ))
}

/// Converts a non-zero ENU direction vector into `(azimuth_rad, elevation_rad)`.
pub fn dir_to_bearing(dir: Vec3) -> Result<(f64, f64), OpticalBeaconError> {
    if !dir.x.is_finite() || !dir.y.is_finite() || !dir.z.is_finite() {
        return Err(OpticalBeaconError::InvalidBearing);
    }
    let n = dir.norm();
    if n <= 1e-12 {
        return Err(OpticalBeaconError::InvalidBearing);
    }
    let az = dir.y.atan2(dir.x);
    let el = (dir.z / n).clamp(-1.0, 1.0).asin();
    Ok((az, el))
}

fn solve_3x3_with_trace_inv(
    a: [[f64; 3]; 3],
    b: [f64; 3],
) -> Result<([f64; 3], f64), OpticalBeaconError> {
    let c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
    let c01 = a[1][2] * a[2][0] - a[1][0] * a[2][2];
    let c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
    let det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
    if !det.is_finite() || det.abs() < 1e-9 {
        return Err(OpticalBeaconError::SingularGeometry);
    }
    let c10 = a[0][2] * a[2][1] - a[0][1] * a[2][2];
    let c11 = a[0][0] * a[2][2] - a[0][2] * a[2][0];
    let c12 = a[0][1] * a[2][0] - a[0][0] * a[2][1];
    let c20 = a[0][1] * a[1][2] - a[0][2] * a[1][1];
    let c21 = a[0][2] * a[1][0] - a[0][0] * a[1][2];
    let c22 = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    let inv = 1.0 / det;
    let x = [
        (b[0] * c00 + b[1] * c10 + b[2] * c20) * inv,
        (b[0] * c01 + b[1] * c11 + b[2] * c21) * inv,
        (b[0] * c02 + b[1] * c12 + b[2] * c22) * inv,
    ];
    let trace_inv = ((c00 + c11 + c22) * inv).max(0.0);
    Ok((x, trace_inv))
}

fn build_ray_system(rays: &[(Vec3, Vec3, f64)], reg: f64) -> ([[f64; 3]; 3], [f64; 3]) {
    let mut a = [[reg, 0.0, 0.0], [0.0, reg, 0.0], [0.0, 0.0, reg]];
    let mut b = [0.0_f64; 3];
    for &(p, u, w) in rays {
        let (uv, pv, p_dot_u) = ([u.x, u.y, u.z], [p.x, p.y, p.z], p.dot(u));
        for r in 0..3 {
            b[r] += w * (pv[r] - uv[r] * p_dot_u);
            for c in 0..3 {
                a[r][c] += w * ((if r == c { 1.0 } else { 0.0 }) - uv[r] * uv[c]);
            }
        }
    }
    (a, b)
}

fn compute_angular_rms(
    position: Vec3,
    rays: &[(Vec3, Vec3, f64)],
) -> Result<f64, OpticalBeaconError> {
    let mut sq_err = 0.0_f64;
    for &(p, u, _) in rays {
        let delta = position.sub(p);
        let dist = delta.norm();
        if dist <= 1e-9 || delta.dot(u) <= 0.0 {
            return Err(OpticalBeaconError::SingularGeometry);
        }
        let ang = (delta.dot(u) / dist).clamp(-1.0, 1.0).acos();
        sq_err += ang * ang;
    }
    Ok((sq_err / rays.len() as f64).sqrt())
}

/// Triangulates a 3D optical beacon position from multi-observer bearing rays.
pub fn localize_optical_beacon(
    observations: &[BearingObservation],
    cfg: &TriangulationConfig,
) -> Result<TriangulatedBeacon, OpticalBeaconError> {
    cfg.validate()?;
    let mut rays: Vec<(Vec3, Vec3, f64)> = Vec::with_capacity(observations.len());
    for obs in observations {
        let p = obs.observer_pos;
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() || !obs.snr_db.is_finite() {
            return Err(OpticalBeaconError::InvalidBearing);
        }
        let u = bearing_to_unit_dir(obs.azimuth_rad, obs.elevation_rad)?;
        if obs.snr_db >= cfg.min_snr_db {
            let w = ((obs.snr_db - cfg.min_snr_db) / 10.0 + 1.0).clamp(0.2, 5.0);
            rays.push((p, u, w));
        }
    }
    if rays.len() < 2 {
        return Err(OpticalBeaconError::InsufficientBearings);
    }
    let mut max_sep = 0.0_f64;
    for i in 0..rays.len() {
        for j in (i + 1)..rays.len() {
            max_sep = max_sep.max(rays[i].1.dot(rays[j].1).abs().clamp(0.0, 1.0).acos());
        }
    }
    if max_sep < cfg.min_angular_sep_rad {
        return Err(OpticalBeaconError::SingularGeometry);
    }
    let (a, b) = build_ray_system(&rays, cfg.regularization);
    let (sol, trace_inv) = solve_3x3_with_trace_inv(a, b)?;
    let position = Vec3::new(sol[0], sol[1], sol[2]);
    let rms_angular_error_rad = compute_angular_rms(position, &rays)?;
    let confidence = ((-rms_angular_error_rad / cfg.max_rms_angle_rad).exp()
        * (rays.len() as f64 / 4.0).clamp(0.5, 1.0))
    .clamp(0.0, 1.0);
    Ok(TriangulatedBeacon {
        position,
        rms_angular_error_rad,
        gdop: trace_inv.sqrt(),
        confidence,
        used_observers: rays.len(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strobe_roundtrip_and_jitter_tolerance() {
        let cfg = StrobeConfig::default();
        let mut pulses = encode_strobe_pulses(0x1337, 0x09, &cfg).unwrap();
        pulses[0].duration_ms *= 1.15;
        if let Some(p) = pulses.iter_mut().find(|p| p.is_lit) {
            p.intensity = 0.85;
        }
        let decoded = decode_strobe_pulses(&pulses, OpticalBand::Infrared850nm, &cfg).unwrap();
        assert_eq!(decoded.beacon_id, 0x1337);
        assert_eq!(decoded.flags, 0x09);
        assert_eq!(decoded.band, OpticalBand::Infrared850nm);
        assert!(decoded.signal_strength > 0.8);
    }

    #[test]
    fn strobe_rejects_preamble_checksum_and_contrast_faults() {
        let cfg = StrobeConfig::default();
        let bad_pre = StrobeConfig {
            preamble: 0x5,
            ..cfg
        };
        let pulses_pre = encode_strobe_pulses(42, 3, &bad_pre).unwrap();
        assert_eq!(
            decode_strobe_pulses(&pulses_pre, OpticalBand::VisibleGreen, &cfg),
            Err(OpticalBeaconError::PreambleMismatch)
        );

        let mut pulses = encode_strobe_pulses(42, 3, &cfg).unwrap();
        let last = pulses.len() - 1;
        pulses[last].is_lit = !pulses[last].is_lit;
        pulses[last].intensity = if pulses[last].is_lit { 1.0 } else { 0.0 };
        assert_eq!(
            decode_strobe_pulses(&pulses, OpticalBand::VisibleRed, &cfg),
            Err(OpticalBeaconError::ChecksumMismatch)
        );

        let mut dim = encode_strobe_pulses(7, 1, &cfg).unwrap();
        dim.iter_mut()
            .filter(|p| p.is_lit)
            .for_each(|p| p.intensity = 0.1);
        assert_eq!(
            decode_strobe_pulses(&dim, OpticalBand::Infrared940nm, &cfg),
            Err(OpticalBeaconError::InvalidStrobeSequence)
        );
        assert_eq!(
            StrobeConfig {
                slot_duration_ms: 0.0,
                ..cfg
            }
            .validate(),
            Err(OpticalBeaconError::InvalidConfig)
        );
    }

    fn make_obs(id: u32, pos: Vec3, target: Vec3, snr_db: f64) -> BearingObservation {
        let (az, el) = dir_to_bearing(target.sub(pos)).unwrap();
        BearingObservation {
            observer_id: id,
            observer_pos: pos,
            azimuth_rad: az,
            elevation_rad: el,
            snr_db,
            band: OpticalBand::Infrared850nm,
        }
    }

    #[test]
    fn triangulates_3d_beacon_and_roundtrips_bearings() {
        let u = bearing_to_unit_dir(0.75, -0.35).unwrap();
        let (az, el) = dir_to_bearing(u).unwrap();
        assert!((az - 0.75).abs() < 1e-9 && (el + 0.35).abs() < 1e-9);

        let truth = Vec3::new(35.0, -20.0, 12.0);
        let obs = [
            make_obs(1, Vec3::new(0.0, 0.0, 0.0), truth, 18.0),
            make_obs(2, Vec3::new(60.0, 10.0, 4.0), truth, 16.0),
            make_obs(3, Vec3::new(10.0, 40.0, 25.0), truth, 20.0),
        ];
        let est = localize_optical_beacon(&obs, &TriangulationConfig::default()).unwrap();
        assert!(est.position.sub(truth).norm() < 1e-3);
        assert!(
            est.rms_angular_error_rad < 1e-6 && est.confidence > 0.7 && est.used_observers == 3
        );
    }

    #[test]
    fn triangulation_rejects_singular_low_snr_and_backward_rays() {
        let cfg = TriangulationConfig::default();
        let parallel = [
            BearingObservation {
                observer_id: 1,
                observer_pos: Vec3::new(0.0, 0.0, 0.0),
                azimuth_rad: 0.2,
                elevation_rad: 0.0,
                snr_db: 12.0,
                band: OpticalBand::VisibleRed,
            },
            BearingObservation {
                observer_id: 2,
                observer_pos: Vec3::new(0.0, 10.0, 0.0),
                azimuth_rad: 0.2,
                elevation_rad: 0.0,
                snr_db: 12.0,
                band: OpticalBand::VisibleRed,
            },
        ];
        assert_eq!(
            localize_optical_beacon(&parallel, &cfg),
            Err(OpticalBeaconError::SingularGeometry)
        );

        let low_snr = [
            BearingObservation {
                snr_db: 1.0,
                ..parallel[0]
            },
            BearingObservation {
                azimuth_rad: 1.2,
                ..parallel[1]
            },
        ];
        assert_eq!(
            localize_optical_beacon(&low_snr, &cfg),
            Err(OpticalBeaconError::InsufficientBearings)
        );

        let backward = [
            BearingObservation {
                observer_id: 1,
                observer_pos: Vec3::new(10.0, 10.0, 0.0),
                azimuth_rad: 0.4,
                elevation_rad: 0.0,
                snr_db: 12.0,
                band: OpticalBand::VisibleGreen,
            },
            BearingObservation {
                observer_id: 2,
                observer_pos: Vec3::new(10.0, -10.0, 0.0),
                azimuth_rad: -0.4,
                elevation_rad: 0.0,
                snr_db: 12.0,
                band: OpticalBand::VisibleGreen,
            },
        ];
        assert_eq!(
            localize_optical_beacon(&backward, &cfg),
            Err(OpticalBeaconError::SingularGeometry)
        );
    }

    #[test]
    fn facing_and_same_way_near_collinear_observers_are_rejected() {
        let cfg = TriangulationConfig::default();
        let obs = |id, pos, az| BearingObservation {
            observer_id: id,
            observer_pos: pos,
            azimuth_rad: az,
            elevation_rad: 0.0,
            snr_db: 12.0,
            band: OpticalBand::Infrared850nm,
        };
        let alpha = 0.5_f64.atan2(50.0);
        let facing = [
            obs(1, Vec3::new(0.0, 0.0, 0.0), alpha),
            obs(
                2,
                Vec3::new(100.0, 0.0, 0.0),
                std::f64::consts::PI - alpha - 0.005,
            ),
        ];
        assert_eq!(
            localize_optical_beacon(&facing, &cfg),
            Err(OpticalBeaconError::SingularGeometry)
        );
        let same_way = [
            obs(1, Vec3::new(0.0, 0.0, 0.0), alpha),
            obs(2, Vec3::new(0.0, 1.0, 0.0), alpha - 0.025),
        ];
        assert_eq!(
            localize_optical_beacon(&same_way, &cfg),
            Err(OpticalBeaconError::SingularGeometry)
        );
        let orthogonal = [
            obs(1, Vec3::new(0.0, 0.0, 0.0), 0.0),
            obs(2, Vec3::new(50.0, -50.0, 0.0), std::f64::consts::FRAC_PI_2),
        ];
        assert!(localize_optical_beacon(&orthogonal, &cfg).is_ok());
    }
}
