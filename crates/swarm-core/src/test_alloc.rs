//! Test-global allocator that tracks allocation requests and bytes.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};

static ALLOC_REQUESTS: AtomicUsize = AtomicUsize::new(0);
static ALLOC_BYTES: AtomicUsize = AtomicUsize::new(0);

struct Counter;

unsafe impl GlobalAlloc for Counter {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOC_REQUESTS.fetch_add(1, Ordering::SeqCst);
        ALLOC_BYTES.fetch_add(layout.size(), Ordering::SeqCst);
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL: Counter = Counter;

/// Resets allocation counters to zero.
pub fn reset() {
    ALLOC_REQUESTS.store(0, Ordering::SeqCst);
    ALLOC_BYTES.store(0, Ordering::SeqCst);
}

/// Returns the number of allocation requests since the last reset.
pub fn requests() -> usize {
    ALLOC_REQUESTS.load(Ordering::SeqCst)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Arc;
    use std::thread;

    #[test]
    fn probe_ignores_other_threads_and_counts_local() {
        let phase = Arc::new(AtomicUsize::new(0));
        let flag = Arc::clone(&phase);
        let worker = thread::spawn(move || {
            while flag.load(Ordering::Acquire) == 0 {
                std::hint::spin_loop();
            }
            let _boxed = Box::new(1u64);
            flag.store(2, Ordering::Release);
        });
        reset();
        phase.store(1, Ordering::Release);
        while phase.load(Ordering::Acquire) != 2 {
            std::hint::spin_loop();
        }
        let unrelated = requests();
        worker.join().unwrap();
        assert_eq!(unrelated, 0);
        reset();
        let _local = Box::new(1u64);
        assert!(requests() >= 1);
    }
}