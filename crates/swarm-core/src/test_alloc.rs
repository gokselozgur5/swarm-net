//! Test allocator that counts requests on the measuring thread.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

thread_local! {
    static LOCAL_REQUESTS: Cell<Option<usize>> = const { Cell::new(None) };
}

struct Counter;

fn record_request() {
    let _ = LOCAL_REQUESTS.try_with(|slot| {
        if let Some(count) = slot.get() {
            slot.set(Some(count.saturating_add(1)));
        }
    });
}

unsafe impl GlobalAlloc for Counter {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record_request();
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL: Counter = Counter;

/// Arms this thread and zeroes its allocation count.
pub fn reset() {
    LOCAL_REQUESTS.with(|slot| slot.set(Some(0)));
}

/// Returns this thread's allocation requests since the last reset.
pub fn requests() -> usize {
    LOCAL_REQUESTS.with(|slot| slot.get().unwrap_or(0))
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
            reset();
            let _boxed = std::hint::black_box(Box::new(1u64));
            let worker_requests = requests();
            flag.store(2, Ordering::Release);
            worker_requests
        });
        reset();
        phase.store(1, Ordering::Release);
        while phase.load(Ordering::Acquire) != 2 {
            std::hint::spin_loop();
        }
        let unrelated = requests();
        assert!(worker.join().unwrap() >= 1);
        assert_eq!(unrelated, 0);
        reset();
        let _local = std::hint::black_box(Box::new(1u64));
        assert!(requests() >= 1);
    }
}
