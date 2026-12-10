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

    /// Looks up `key`, promoting it to most-recently-used on hit.
    pub fn get(&mut self, key: &K) -> Option<&V> {
        if let Some(pos) = self.entries.iter().position(|(k, _)| k == key) {
            self.hits += 1;
            if pos > 0 {
                if let Some(entry) = self.entries.remove(pos) {
                    self.entries.push_front(entry);
                }
            }
            self.entries.front().map(|(_, v)| v)
        } else {
            self.misses += 1;
            None
        }
    }

    /// Inserts or updates `key` as most-recently-used, returning any evicted `(K, V)`.
    pub fn put(&mut self, key: K, value: V) -> Option<(K, V)> {
        if let Some(pos) = self.entries.iter().position(|(k, _)| k == &key) {
            self.entries.remove(pos);
            self.entries.push_front((key, value));
            return None;
        }
        let evicted = if self.entries.len() == self.capacity {
            self.evictions += 1;
            self.entries.pop_back()
        } else {
            None
        };
        self.entries.push_front((key, value));
        evicted
    }

    /// Removes `key` if present and returns its value.
    pub fn remove(&mut self, key: &K) -> Option<V> {
        self.entries
            .iter()
            .position(|(k, _)| k == key)
            .and_then(|pos| self.entries.remove(pos))
            .map(|(_, v)| v)
    }

    /// Removes all entries from the cache without resetting counters.
    pub fn clear(&mut self) {
        self.entries.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_capacity_rejected() {
        let res: Result<FixedLruCache<u32, u32>, _> = FixedLruCache::new(0);
        assert_eq!(res.unwrap_err(), LruCacheError::ZeroCapacity);
    }

    #[test]
    fn put_get_and_lru_eviction() {
        let mut cache = FixedLruCache::new(2).unwrap();
        assert_eq!(cache.put("a", 1), None);
        assert_eq!(cache.put("b", 2), None);
        assert_eq!(cache.get(&"a"), Some(&1)); // "b" is now LRU
        assert_eq!(cache.put("c", 3), Some(("b", 2)));
        assert_eq!(cache.get(&"b"), None);
        assert_eq!(cache.get(&"a"), Some(&1));
        assert_eq!(cache.get(&"c"), Some(&3));
        let s = cache.stats();
        assert_eq!((s.hits, s.misses, s.evictions, s.len), (3, 1, 1, 2));
        assert!((s.hit_rate() - 0.75).abs() < 1e-9);
    }

    #[test]
    fn update_remove_and_clear() {
        let mut cache = FixedLruCache::new(2).unwrap();
        cache.put(1, "x");
        assert_eq!(cache.put(1, "y"), None);
        assert_eq!(cache.get(&1), Some(&"y"));
        assert_eq!(cache.remove(&1), Some("y"));
        assert!(cache.is_empty());
        cache.put(2, "z");
        cache.clear();
        assert_eq!(cache.len(), 0);
    }
}
