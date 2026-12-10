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
