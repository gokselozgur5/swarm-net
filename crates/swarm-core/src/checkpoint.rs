//! Deterministic state checkpointing and rollback for swarm-net.

use std::collections::{HashMap, VecDeque};
use std::fmt;
use std::rc::Rc;

/// Errors returned by checkpoint operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CheckpointError {
    EmptyId,
    DuplicateId(String),
    NotFound(String),
    CorruptChecksum { expected: u64, actual: u64 },
    InvalidCapacity,
}

impl fmt::Display for CheckpointError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyId => write!(f, "checkpoint id must not be empty"),
            Self::DuplicateId(id) => write!(f, "duplicate checkpoint id: {id}"),
            Self::NotFound(id) => write!(f, "checkpoint not found: {id}"),
            Self::CorruptChecksum { expected, actual } => {
                write!(
                    f,
                    "checksum mismatch: expected {expected:#x}, got {actual:#x}"
                )
            }
            Self::InvalidCapacity => write!(f, "capacity must be greater than zero"),
        }
    }
}

impl std::error::Error for CheckpointError {}

/// A single checksummed state snapshot.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Checkpoint {
    /// Shared with the index key and the FIFO entry.
    pub id: Rc<str>,
    pub seq: u64,
    pub timestamp_ms: u64,
    pub checksum: u64,
    pub payload: Vec<u8>,
}

/// Computes a deterministic 64-bit FNV-1a checksum over `data`.
pub fn fnv1a_64(data: &[u8]) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for &byte in data {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0100_0000_01b3);
    }
    hash
}

/// Bounded, ordered store of checksummed state checkpoints.
#[derive(Debug, Clone)]
pub struct CheckpointStore {
    max_entries: usize,
    next_seq: u64,
    order: VecDeque<Rc<str>>,
    checkpoints: HashMap<Rc<str>, Checkpoint>,
}

impl CheckpointStore {
    pub fn new(max_entries: usize) -> Result<Self, CheckpointError> {
        if max_entries == 0 {
            return Err(CheckpointError::InvalidCapacity);
        }
        Ok(Self {
            max_entries,
            next_seq: 1,
            order: VecDeque::with_capacity(max_entries),
            checkpoints: HashMap::with_capacity(max_entries),
        })
    }

    pub fn save(
        &mut self,
        id: impl Into<String>,
        timestamp_ms: u64,
        payload: Vec<u8>,
    ) -> Result<u64, CheckpointError> {
        let id = id.into();
        if id.is_empty() {
            return Err(CheckpointError::EmptyId);
        }
        if self.checkpoints.contains_key(id.as_str()) {
            return Err(CheckpointError::DuplicateId(id));
        }
        if self.order.len() == self.max_entries {
            let evicted = self
                .order
                .pop_front()
                .expect("fifo length matches capacity");
            self.checkpoints.remove(evicted.as_ref());
        }
        let seq = self.next_seq;
        self.next_seq += 1;
        let checksum = fnv1a_64(&payload);
        let id: Rc<str> = Rc::from(id);
        let checkpoint = Checkpoint {
            id: Rc::clone(&id),
            seq,
            timestamp_ms,
            checksum,
            payload,
        };
        self.checkpoints.insert(Rc::clone(&id), checkpoint);
        self.order.push_back(id);
        Ok(seq)
    }

    pub fn restore(&self, id: &str) -> Result<&[u8], CheckpointError> {
        let cp = self
            .checkpoints
            .get(id)
            .ok_or_else(|| CheckpointError::NotFound(id.to_string()))?;
        let actual = fnv1a_64(&cp.payload);
        if actual != cp.checksum {
            return Err(CheckpointError::CorruptChecksum {
                expected: cp.checksum,
                actual,
            });
        }
        Ok(&cp.payload)
    }

    pub fn rollback_to(&mut self, id: &str) -> Result<usize, CheckpointError> {
        let keep = self
            .order
            .iter()
            .position(|entry_id| entry_id.as_ref() == id)
            .ok_or_else(|| CheckpointError::NotFound(id.to_string()))?;
        let removed = self.order.len() - (keep + 1);
        for dropped in self.order.drain(keep + 1..) {
            self.checkpoints.remove(dropped.as_ref());
        }
        Ok(removed)
    }

    pub fn latest(&self) -> Option<&Checkpoint> {
        self.order.back().and_then(|id| self.checkpoints.get(id))
    }

    pub fn len(&self) -> usize {
        self.order.len()
    }
    pub fn is_empty(&self) -> bool {
        self.order.is_empty()
    }

    pub fn retained_ids(&self) -> Vec<String> {
        self.order.iter().map(|id| id.to_string()).collect()
    }

    pub fn iter_retained_ids(&self) -> impl DoubleEndedIterator<Item = &str> + '_ {
        self.order.iter().map(|id| id.as_ref())
    }

    #[cfg(test)]
    fn test_checkpoint_payload_mut(&mut self, id: &str) -> Option<&mut Vec<u8>> {
        self.checkpoints.get_mut(id).map(|cp| &mut cp.payload)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn save_restore_and_rollback_work() {
        let mut store = CheckpointStore::new(2).unwrap();
        assert!(store.is_empty());
        assert_eq!(store.save("cp-1", 100, b"alpha".to_vec()).unwrap(), 1);
        assert_eq!(store.save("cp-2", 200, b"beta".to_vec()).unwrap(), 2);
        assert_eq!(store.save("cp-3", 300, b"gamma".to_vec()).unwrap(), 3);
        assert_eq!(store.len(), 2);
        assert_eq!(
            store.restore("cp-1"),
            Err(CheckpointError::NotFound("cp-1".into()))
        );
        assert_eq!(store.restore("cp-2").unwrap(), b"beta");
        assert_eq!(store.rollback_to("cp-2").unwrap(), 1);
        assert_eq!(&*store.latest().unwrap().id, "cp-2");
    }

    #[test]
    fn rejects_invalid_inputs_and_detects_corruption() {
        assert_eq!(
            CheckpointStore::new(0).unwrap_err(),
            CheckpointError::InvalidCapacity
        );
        let mut store = CheckpointStore::new(4).unwrap();
        assert_eq!(store.save("", 1, vec![]), Err(CheckpointError::EmptyId));
        store.save("cp-a", 10, b"ok".to_vec()).unwrap();
        assert_eq!(
            store.save("cp-a", 20, vec![]),
            Err(CheckpointError::DuplicateId("cp-a".into()))
        );
        store.test_checkpoint_payload_mut("cp-a").unwrap()[0] ^= 0xff;
        assert!(matches!(
            store.restore("cp-a"),
            Err(CheckpointError::CorruptChecksum { .. })
        ));
    }

    fn fixed_width_ids(count: usize) -> Vec<String> {
        (0..count).map(|i| format!("{:012}", i)).collect()
    }

    fn fill_unique_empty_payload(store: &mut CheckpointStore, ids: &[String]) {
        let empty: Vec<u8> = Vec::new();
        for (index, id) in ids.iter().enumerate() {
            store.save(id, index as u64, empty.clone()).unwrap();
        }
    }

    mod regression {
        use super::*;

        #[test]
        fn duplicate_in_full_store_preserves_order_and_contents() {
            let ids = fixed_width_ids(8);
            let mut store = CheckpointStore::new(ids.len()).unwrap();
            fill_unique_empty_payload(&mut store, &ids);
            let order = store.retained_ids();
            assert_eq!(
                store.save(ids[3].clone(), 99, vec![0xee]),
                Err(CheckpointError::DuplicateId(ids[3].clone()))
            );
            assert_eq!(store.len(), ids.len());
            assert_eq!(store.retained_ids(), order);
            assert_eq!(store.restore(&ids[0]).unwrap(), &[] as &[u8]);
            assert_eq!(store.restore(ids.last().unwrap()).unwrap(), &[] as &[u8]);
        }

        #[test]
        fn evicted_id_reused_gets_strictly_increasing_sequence() {
            let mut store = CheckpointStore::new(2).unwrap();
            assert_eq!(store.save("aaaaaaaaaaaa", 1, vec![1]).unwrap(), 1);
            assert_eq!(store.save("bbbbbbbbbbbb", 2, vec![2]).unwrap(), 2);
            assert_eq!(store.save("cccccccccccc", 3, vec![3]).unwrap(), 3);
            assert_eq!(
                store.restore("aaaaaaaaaaaa"),
                Err(CheckpointError::NotFound("aaaaaaaaaaaa".into()))
            );
            let seq = store.save("aaaaaaaaaaaa", 4, vec![4]).unwrap();
            assert_eq!(seq, 4);
            assert!(seq > 3);
        }

        #[test]
        fn rollback_discards_newer_and_allows_id_reuse() {
            let mut store = CheckpointStore::new(8).unwrap();
            assert_eq!(store.save("aaaaaaaaaaaa", 1, b"one".to_vec()).unwrap(), 1);
            assert_eq!(store.save("bbbbbbbbbbbb", 2, b"two".to_vec()).unwrap(), 2);
            assert_eq!(store.save("cccccccccccc", 3, b"three".to_vec()).unwrap(), 3);
            assert_eq!(store.rollback_to("aaaaaaaaaaaa").unwrap(), 2);
            assert_eq!(store.len(), 1);
            assert_eq!(
                store
                    .save("bbbbbbbbbbbb", 4, b"two-again".to_vec())
                    .unwrap(),
                4
            );
            assert_eq!(
                store
                    .save("cccccccccccc", 5, b"three-again".to_vec())
                    .unwrap(),
                5
            );
            assert_eq!(store.restore("bbbbbbbbbbbb").unwrap(), b"two-again");
        }

        #[test]
        fn restore_oldest_and_newest_retained_after_full_store() {
            let cap = 128usize;
            let mut store = CheckpointStore::new(cap).unwrap();
            let empty: Vec<u8> = Vec::new();
            for i in 0..cap {
                store
                    .save(format!("{:012}", i), i as u64, empty.clone())
                    .unwrap();
            }
            for i in cap..cap + 64 {
                store
                    .save(format!("{:012}", i), i as u64, empty.clone())
                    .unwrap();
            }
            let oldest = format!("{:012}", 64);
            let newest = format!("{:012}", cap + 63);
            assert_eq!(store.restore(&oldest).unwrap(), &[] as &[u8]);
            assert_eq!(store.restore(&newest).unwrap(), &[] as &[u8]);
        }

        fn alloc_requests_for_owned_save(cap: usize, owned: String) -> usize {
            let mut store = CheckpointStore::new(cap).unwrap();
            fill_unique_empty_payload(&mut store, &fixed_width_ids(cap));
            let empty = Vec::new();
            crate::test_alloc::reset();
            store.save(owned, 0, empty).unwrap();
            crate::test_alloc::requests()
        }

        #[test]
        fn caller_owned_short_and_long_ids_do_not_copy_text() {
            let short = "s".repeat(12);
            let long = "L".repeat(1_024);
            let short_req = alloc_requests_for_owned_save(8, short);
            let long_req = alloc_requests_for_owned_save(8, long);
            assert_eq!(short_req, long_req);
            assert!(long_req < 2, "owned id save allocated {long_req}");
        }

        #[test]
        fn full_store_steady_save_retains_the_newest_window() {
            let cap = 8_192usize;
            let extra = 100usize;
            let ids = fixed_width_ids(cap + extra);
            let mut store = CheckpointStore::new(cap).unwrap();
            fill_unique_empty_payload(&mut store, &ids);
            assert_eq!(store.len(), cap);
            assert_eq!(
                store.restore(&ids[0]),
                Err(CheckpointError::NotFound(ids[0].clone()))
            );
            assert_eq!(store.restore(&ids[extra]).unwrap(), &[] as &[u8]);
            assert_eq!(store.restore(ids.last().unwrap()).unwrap(), &[] as &[u8]);
            assert_eq!(store.iter_retained_ids().next(), Some(ids[extra].as_str()));
            assert_eq!(
                store.iter_retained_ids().next_back(),
                Some(ids.last().unwrap().as_str())
            );
        }

        #[test]
        fn borrowed_listing_reads_one_id_without_cloning_the_rest() {
            let empty = CheckpointStore::new(1).unwrap();
            assert!(empty.iter_retained_ids().next().is_none());
            assert!(empty.iter_retained_ids().next_back().is_none());

            let cap = 8_192usize;
            let mut store = CheckpointStore::new(cap).unwrap();
            fill_unique_empty_payload(&mut store, &fixed_width_ids(cap));
            crate::test_alloc::reset();
            let oldest = store.iter_retained_ids().next().unwrap();
            assert_eq!(oldest, "000000000000");
            assert_eq!(crate::test_alloc::requests(), 0);
            crate::test_alloc::reset();
            let newest = store.iter_retained_ids().next_back().unwrap();
            assert_eq!(newest, "000000008191");
            assert_eq!(crate::test_alloc::requests(), 0);

            store.save("zzzzzzzzzzzz", 1, Vec::new()).unwrap();
            let owned = store.retained_ids();
            let borrowed: Vec<&str> = store.iter_retained_ids().collect();
            assert_eq!(
                borrowed,
                owned.iter().map(String::as_str).collect::<Vec<_>>()
            );
            let snapshot = owned;
            store.rollback_to(&snapshot[0]).unwrap();
            store.save("zzzzzzzzzzzz", 2, Vec::new()).unwrap();
            assert_eq!(snapshot[0], "000000000001");
            let again: Vec<&str> = store.iter_retained_ids().collect();
            assert_eq!(
                again,
                store
                    .retained_ids()
                    .iter()
                    .map(String::as_str)
                    .collect::<Vec<_>>()
            );
            assert_eq!(again.len(), 2);
        }
    }

    mod full_store_fixture {
        use super::*;
        use std::time::Instant;

        fn measure_full_store(cap: usize) -> (u128, u128, u128) {
            let ids = fixed_width_ids(cap + 32);
            let mut store = CheckpointStore::new(cap).unwrap();
            let empty: Vec<u8> = Vec::new();
            fill_unique_empty_payload(&mut store, &ids[..cap]);
            let save_start = Instant::now();
            for id in &ids[cap..] {
                store.save(id.clone(), 0, empty.clone()).unwrap();
            }
            let save_ns = save_start.elapsed().as_nanos() / 32;
            let newest = store.iter_retained_ids().next_back().unwrap();
            let oldest = store.iter_retained_ids().next().unwrap();
            let newest_start = Instant::now();
            for _ in 0..32 {
                let _ = store.restore(&newest).unwrap();
            }
            let newest_ns = newest_start.elapsed().as_nanos() / 32;
            let oldest_start = Instant::now();
            for _ in 0..32 {
                let _ = store.restore(&oldest).unwrap();
            }
            let oldest_ns = oldest_start.elapsed().as_nanos() / 32;
            (save_ns, newest_ns, oldest_ns)
        }

        #[test]
        #[ignore = "record release timings outside ordinary unit tests"]
        fn record_release_timings_at_fixed_capacities() {
            let profile = if cfg!(debug_assertions) {
                "debug"
            } else {
                "release"
            };
            for cap in [32usize, 512, 8_192] {
                let (save_ns, newest_ns, oldest_ns) = measure_full_store(cap);
                eprintln!(
                    "profile={profile} capacity={cap} save_ns={save_ns} newest_lookup_ns={newest_ns} oldest_lookup_ns={oldest_ns}"
                );
            }
        }
    }
}
