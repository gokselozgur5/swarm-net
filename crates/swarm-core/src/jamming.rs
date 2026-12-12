use crate::vec3::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JamError;

fn ensure_finite_position(pos: Vec3) -> Result<(), JamError> {
    if pos.x.is_finite() && pos.y.is_finite() && pos.z.is_finite() {
        return Ok(());
    }
    Err(JamError)
}

/// Spherical RF jamming zone with packet-loss probability.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JamZone {
    pub center: Vec3,
    pub radius: f64,
    pub loss_prob: f64,
}

impl JamZone {
    /// Create a jamming zone. Loss is clamped to [0.0, 1.0].
    /// Non-finite centers and NaN radius or loss are rejected before clamping.
    pub fn new(center: Vec3, radius: f64, loss_prob: f64) -> Result<Self, JamError> {
        ensure_finite_position(center)?;
        if radius.is_nan() || loss_prob.is_nan() {
            return Err(JamError);
        }
        Ok(Self {
            center,
            radius: radius.max(0.0),
            loss_prob: loss_prob.clamp(0.0, 1.0),
        })
    }

    /// Return true when `pos` lies inside or on the zone boundary.
    pub fn contains(&self, pos: Vec3) -> Result<bool, JamError> {
        ensure_finite_position(pos)?;
        Ok(self.center.sub(pos).norm() <= self.radius)
    }
}

/// Deterministic pseudo-random roll in [0.0, 1.0) from packet metadata.
pub fn deterministic_roll(src_id: u64, dst_id: u64, seq: u64, seed: u64) -> f64 {
    let mut x = src_id.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    x ^= dst_id.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x ^= seq.wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^= seed;
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^= x >> 31;
    (x >> 11) as f64 / ((1u64 << 53) as f64)
}

/// Evaluate whether a packet is dropped by a single zone at `pos`.
pub fn is_packet_dropped(
    zone: &JamZone,
    pos: Vec3,
    src_id: u64,
    dst_id: u64,
    seq: u64,
    seed: u64,
) -> Result<bool, JamError> {
    Ok(zone.contains(pos)? && deterministic_roll(src_id, dst_id, seq, seed) < zone.loss_prob)
}

/// Multi-zone packet-loss filter with a fixed deterministic seed.
#[derive(Debug, Clone, Default)]
pub struct JammingFilter {
    pub zones: Vec<JamZone>,
    pub seed: u64,
}

impl JammingFilter {
    pub fn new(zones: Vec<JamZone>, seed: u64) -> Self {
        Self { zones, seed }
    }

    /// Return true if any active zone drops the packet at `pos`.
    pub fn should_drop(
        &self,
        pos: Vec3,
        src_id: u64,
        dst_id: u64,
        seq: u64,
    ) -> Result<bool, JamError> {
        ensure_finite_position(pos)?;
        for (idx, zone) in self.zones.iter().enumerate() {
            let zone_seed = self
                .seed
                .wrapping_add((idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
            if is_packet_dropped(zone, pos, src_id, dst_id, seq, zone_seed)? {
                return Ok(true);
            }
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jam_zone_contains_and_clamps() {
        let z = JamZone::new(Vec3::new(0.0, 0.0, 0.0), 10.0, 1.5).unwrap();
        assert_eq!(z.loss_prob, 1.0);
        assert!(z.contains(Vec3::new(6.0, 8.0, 0.0)).unwrap());
        assert!(!z.contains(Vec3::new(10.1, 0.0, 0.0)).unwrap());
    }

    #[test]
    fn new_rejects_nan_radius_and_keeps_clamped_loss() {
        let origin = Vec3::new(0.0, 0.0, 0.0);
        assert!(JamZone::new(origin, f64::NAN, 1.0).is_err());
        let z = JamZone::new(origin, 10.0, 1.5).unwrap();
        assert_eq!(z.loss_prob, 1.0);
        assert_eq!(z.contains(Vec3::new(6.0, 8.0, 0.0)), Ok(true));
    }

    #[test]
    fn contains_rejects_non_finite_position() {
        let z = JamZone::new(Vec3::new(0.0, 0.0, 0.0), 10.0, 1.0).unwrap();
        assert!(z.contains(Vec3::new(f64::NAN, 0.0, 0.0)).is_err());
        assert_eq!(z.contains(Vec3::new(6.0, 8.0, 0.0)), Ok(true));
    }

    #[test]
    fn deterministic_filter_is_reproducible() {
        let z = JamZone::new(Vec3::new(0.0, 0.0, 0.0), 5.0, 0.5).unwrap();
        let filter = JammingFilter::new(vec![z], 42);
        let pos = Vec3::new(1.0, 1.0, 0.0);
        let first = filter.should_drop(pos, 1, 2, 99).unwrap();
        let far = Vec3::new(10.0, 0.0, 0.0);
        assert_eq!(first, filter.should_drop(pos, 1, 2, 99).unwrap());
        assert!(!filter.should_drop(far, 1, 2, 99).unwrap());
    }

    #[test]
    fn overlapping_zones_compound_independently() {
        let z1 = JamZone::new(Vec3::new(0.0, 0.0, 0.0), 10.0, 0.5).unwrap();
        let z2 = JamZone::new(Vec3::new(1.0, 0.0, 0.0), 10.0, 0.5).unwrap();
        let filter = JammingFilter::new(vec![z1, z2], 42);
        let pos = Vec3::new(0.5, 0.0, 0.0);
        let total = 20_000u64;
        let dropped = (0..total)
            .filter(|&seq| filter.should_drop(pos, 1, 2, seq).unwrap())
            .count();
        let rate = dropped as f64 / total as f64;
        assert!(
            (rate - 0.75).abs() < 0.02,
            "expected combined drop rate near 0.75, got {rate:.4}"
        );
    }
}
