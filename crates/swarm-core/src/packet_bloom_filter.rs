//! Fixed-bit-array double-hashing Bloom filter for mesh packet deduplication.

/// Configuration for [`PacketBloomFilter`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BloomConfig {
    /// Total number of bits in the filter.
    pub num_bits: usize,
    /// Number of hash probes per item (`k`).
    pub num_hashes: usize,
}

/// Errors returned by [`PacketBloomFilter`] construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BloomError {
    /// `num_bits` must be greater than zero.
    ZeroBits,
    /// `num_hashes` must be greater than zero.
    ZeroHashes,
}

/// Fixed-size double-hashing Bloom filter.
#[derive(Debug, Clone)]
pub struct PacketBloomFilter {
    pub(crate) config: BloomConfig,
    pub(crate) words: Vec<u64>,
    pub(crate) inserted_count: usize,
}

impl PacketBloomFilter {
    /// Create a new Bloom filter after validating configuration.
    pub fn new(config: BloomConfig) -> Result<Self, BloomError> {
        if config.num_bits == 0 {
            return Err(BloomError::ZeroBits);
        }
        if config.num_hashes == 0 {
            return Err(BloomError::ZeroHashes);
        }
        let word_count = config.num_bits.div_ceil(64);
        Ok(Self {
            config,
            words: vec![0; word_count],
            inserted_count: 0,
        })
    }
}

fn fnv1a_64(data: &[u8]) -> u64 {
    let mut hash: u64 = 0xcbf29ce484222325;
    for &b in data {
        hash ^= b as u64;
        hash = hash.wrapping_mul(0x100000001b3);
    }
    hash
}

fn djb2_64(data: &[u8]) -> u64 {
    let mut hash: u64 = 5381;
    for &b in data {
        hash = hash
            .wrapping_shl(5)
            .wrapping_add(hash)
            .wrapping_add(b as u64);
    }
    hash
}

impl PacketBloomFilter {
    fn probe_bit(&self, h1: u64, h2: u64, i: usize) -> usize {
        let combined = h1.wrapping_add((i as u64).wrapping_mul(h2));
        (combined as usize) % self.config.num_bits
    }

    /// Insert a packet payload or ID into the filter.
    pub fn insert(&mut self, item: &[u8]) {
        let (h1, h2) = (fnv1a_64(item), djb2_64(item));
        for i in 0..self.config.num_hashes {
            let bit = self.probe_bit(h1, h2, i);
            self.words[bit / 64] |= 1u64 << (bit % 64);
        }
        self.inserted_count += 1;
    }

    /// Return `true` if `item` may be in the filter, `false` if definitely absent.
    pub fn contains(&self, item: &[u8]) -> bool {
        let (h1, h2) = (fnv1a_64(item), djb2_64(item));
        (0..self.config.num_hashes).all(|i| {
            let bit = self.probe_bit(h1, h2, i);
            (self.words[bit / 64] & (1u64 << (bit % 64))) != 0
        })
    }

    /// Reset all bits and the inserted item counter.
    pub fn clear(&mut self) {
        self.words.fill(0);
        self.inserted_count = 0;
    }

    /// Fraction of bits currently set in `[0.0, 1.0]`.
    pub fn fill_ratio(&self) -> f64 {
        let set_bits: u32 = self.words.iter().map(|w| w.count_ones()).sum();
        set_bits as f64 / self.config.num_bits as f64
    }

    /// Estimated false-positive probability `(1 - exp(-k * n / m))^k`.
    pub fn estimated_fp_rate(&self) -> f64 {
        let k = self.config.num_hashes as f64;
        let n = self.inserted_count as f64;
        let m = self.config.num_bits as f64;
        (1.0 - (-k * n / m).exp()).powf(k)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guards_reject_zero_bits_and_hashes() {
        assert_eq!(
            PacketBloomFilter::new(BloomConfig {
                num_bits: 0,
                num_hashes: 3
            })
            .unwrap_err(),
            BloomError::ZeroBits
        );
        assert_eq!(
            PacketBloomFilter::new(BloomConfig {
                num_bits: 64,
                num_hashes: 0
            })
            .unwrap_err(),
            BloomError::ZeroHashes
        );
    }

    #[test]
    fn insert_contains_and_clear_roundtrip() {
        let mut bf = PacketBloomFilter::new(BloomConfig {
            num_bits: 256,
            num_hashes: 4,
        })
        .unwrap();
        assert!(!bf.contains(b"pkt-1"));
        bf.insert(b"pkt-1");
        bf.insert(b"pkt-2");
        assert!(bf.contains(b"pkt-1"));
        assert!(bf.contains(b"pkt-2"));
        assert!(bf.fill_ratio() > 0.0);
        assert!(bf.estimated_fp_rate() > 0.0);
        bf.clear();
        assert!(!bf.contains(b"pkt-1"));
        assert_eq!(bf.fill_ratio(), 0.0);
        assert_eq!(bf.estimated_fp_rate(), 0.0);
    }
}
