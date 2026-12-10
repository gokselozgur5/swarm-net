use std::collections::VecDeque;

/// Errors returned by [`SlidingWindowSum`] construction or updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlidingWindowError {
    ZeroWindowSize,
    NonFiniteSample,
}

/// Snapshot of the current sliding-window statistics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindowSnapshot {
    pub count: usize,
    pub sum: f64,
    pub mean: f64,
    pub min: Option<f64>,
    pub max: Option<f64>,
}

/// Fixed-size O(1) sliding-window sum, moving average, and min/max tracker.
#[derive(Debug, Clone)]
pub struct SlidingWindowSum {
    capacity: usize,
    ring: VecDeque<f64>,
    min_q: VecDeque<(usize, f64)>,
    max_q: VecDeque<(usize, f64)>,
    sum: f64,
    seq: usize,
}

impl SlidingWindowSum {
    /// Creates a new tracker with the given non-zero window capacity.
    pub fn new(capacity: usize) -> Result<Self, SlidingWindowError> {
        if capacity == 0 {
            return Err(SlidingWindowError::ZeroWindowSize);
        }
        Ok(Self {
            capacity,
            ring: VecDeque::with_capacity(capacity),
            min_q: VecDeque::with_capacity(capacity),
            max_q: VecDeque::with_capacity(capacity),
            sum: 0.0,
            seq: 0,
        })
    }
}

impl SlidingWindowSum {
    /// Pushes a finite sample and updates O(1) sum, mean, and min/max.
    pub fn push(&mut self, value: f64) -> Result<WindowSnapshot, SlidingWindowError> {
        if !value.is_finite() {
            return Err(SlidingWindowError::NonFiniteSample);
        }
        if self.ring.len() == self.capacity {
            if let Some(evicted) = self.ring.pop_front() {
                self.sum -= evicted;
            }
            let min_expired = self.seq - self.capacity;
            if self
                .min_q
                .front()
                .is_some_and(|&(idx, _)| idx == min_expired)
            {
                self.min_q.pop_front();
            }
            if self
                .max_q
                .front()
                .is_some_and(|&(idx, _)| idx == min_expired)
            {
                self.max_q.pop_front();
            }
        }
        let idx = self.seq;
        self.seq += 1;
        self.ring.push_back(value);
        self.sum += value;
        while self.min_q.back().is_some_and(|&(_, v)| v >= value) {
            self.min_q.pop_back();
        }
        self.min_q.push_back((idx, value));
        while self.max_q.back().is_some_and(|&(_, v)| v <= value) {
            self.max_q.pop_back();
        }
        self.max_q.push_back((idx, value));
        Ok(self.snapshot())
    }

    /// Returns the current window statistics without mutating state.
    pub fn snapshot(&self) -> WindowSnapshot {
        let count = self.ring.len();
        let mean = if count == 0 {
            0.0
        } else {
            self.sum / count as f64
        };
        WindowSnapshot {
            count,
            sum: self.sum,
            mean,
            min: self.min_q.front().map(|&(_, v)| v),
            max: self.max_q.front().map(|&(_, v)| v),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_zero_window_and_non_finite_samples() {
        assert_eq!(
            SlidingWindowSum::new(0).unwrap_err(),
            SlidingWindowError::ZeroWindowSize
        );
        let mut tracker = SlidingWindowSum::new(3).unwrap();
        assert_eq!(
            tracker.push(f64::NAN).unwrap_err(),
            SlidingWindowError::NonFiniteSample
        );
        assert_eq!(
            tracker.push(f64::INFINITY).unwrap_err(),
            SlidingWindowError::NonFiniteSample
        );
    }

    #[test]
    fn tracks_sliding_sum_mean_min_and_max() {
        let mut tracker = SlidingWindowSum::new(3).unwrap();
        assert_eq!(tracker.snapshot().count, 0);
        let s1 = tracker.push(10.0).unwrap();
        assert_eq!(
            (s1.count, s1.sum, s1.mean, s1.min, s1.max),
            (1, 10.0, 10.0, Some(10.0), Some(10.0))
        );
        tracker.push(20.0).unwrap();
        let s3 = tracker.push(5.0).unwrap();
        assert_eq!(
            (s3.count, s3.sum, s3.min, s3.max),
            (3, 35.0, Some(5.0), Some(20.0))
        );
        let s4 = tracker.push(15.0).unwrap();
        assert_eq!(
            (s4.count, s4.sum, s4.min, s4.max),
            (3, 40.0, Some(5.0), Some(20.0))
        );
        let s5 = tracker.push(25.0).unwrap();
        assert_eq!(
            (s5.count, s5.sum, s5.min, s5.max),
            (3, 45.0, Some(5.0), Some(25.0))
        );
    }
}
