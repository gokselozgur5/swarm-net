//! Bounded-capacity deterministic LRU cache with hit/miss and eviction stats.

use std::collections::VecDeque;
use std::fmt;

/// Errors returned by [`FixedLruCache`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LruCacheError {
    ZeroCapacity,
}

impl fmt::Display for LruCacheError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ZeroCapacity => write!(f, "LRU cache capacity must be greater than zero"),
        }
    }
}

impl std::error::Error for LruCacheError {}

/// Snapshot of cache hit, miss, and eviction counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LruStats {
    pub hits: u64,
    pub misses: u64,
    pub evictions: u64,
    pub len: usize,
    pub capacity: usize,
}

impl LruStats {
    /// Returns the hit ratio in `[0.0, 1.0]`, or `0.0` when no lookups occurred.
    pub fn hit_rate(&self) -> f64 {
        let total = self.hits + self.misses;
        if total == 0 {
            0.0
        } else {
            self.hits as f64 / total as f64
        }
    }
}

/// Deterministic bounded-capacity Least-Recently-Used key-value cache.
#[derive(Debug, Clone)]
pub struct FixedLruCache<K, V> {
    capacity: usize,
    entries: VecDeque<(K, V)>,
    hits: u64,
    misses: u64,
    evictions: u64,
}

impl<K: PartialEq, V> FixedLruCache<K, V> {
    /// Creates a new cache with the given positive capacity.
    pub fn new(capacity: usize) -> Result<Self, LruCacheError> {
        if capacity == 0 {
            return Err(LruCacheError::ZeroCapacity);
        }
        Ok(Self {
            capacity,
            entries: VecDeque::with_capacity(capacity),
            hits: 0,
            misses: 0,
            evictions: 0,
        })
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn capacity(&self) -> usize {
        self.capacity
    }

    pub fn stats(&self) -> LruStats {
        LruStats {
            hits: self.hits,
            misses: self.misses,
            evictions: self.evictions,
            len: self.entries.len(),
            capacity: self.capacity,
        }
    }
}
