//! Distributed fixed-size vector clock for swarm event ordering.

/// Causal relationship between two vector clocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CausalOrder {
    Equal,
    Before,
    After,
    Concurrent,
}

/// Validation errors for vector clock operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VectorClockError {
    ZeroNodes,
    NodeOutOfBounds { node_id: usize, len: usize },
    LengthMismatch { expected: usize, actual: usize },
}

/// Fixed-size vector clock tracking logical timestamps per node.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LamportVectorClock {
    clocks: Vec<u64>,
}

impl LamportVectorClock {
    /// Create a new vector clock initialized to zero for `num_nodes` nodes.
    pub fn new(num_nodes: usize) -> Result<Self, VectorClockError> {
        if num_nodes == 0 {
            return Err(VectorClockError::ZeroNodes);
        }
        Ok(Self {
            clocks: vec![0; num_nodes],
        })
    }

    pub fn len(&self) -> usize {
        self.clocks.len()
    }

    pub fn is_empty(&self) -> bool {
        self.clocks.is_empty()
    }

    pub fn as_slice(&self) -> &[u64] {
        &self.clocks
    }

    fn check_node(&self, node_id: usize) -> Result<(), VectorClockError> {
        if node_id >= self.clocks.len() {
            return Err(VectorClockError::NodeOutOfBounds {
                node_id,
                len: self.clocks.len(),
            });
        }
        Ok(())
    }

    fn check_len(&self, other: &Self) -> Result<(), VectorClockError> {
        if self.clocks.len() != other.clocks.len() {
            return Err(VectorClockError::LengthMismatch {
                expected: self.clocks.len(),
                actual: other.clocks.len(),
            });
        }
        Ok(())
    }
}

impl LamportVectorClock {
    /// Increment the local clock entry for `node_id`.
    pub fn tick(&mut self, node_id: usize) -> Result<u64, VectorClockError> {
        self.check_node(node_id)?;
        self.clocks[node_id] += 1;
        Ok(self.clocks[node_id])
    }

    /// Merge `other` into `self` using elementwise maximum.
    pub fn merge(&mut self, other: &Self) -> Result<(), VectorClockError> {
        self.check_len(other)?;
        for (a, &b) in self.clocks.iter_mut().zip(other.clocks.iter()) {
            if b > *a {
                *a = b;
            }
        }
        Ok(())
    }

    /// Determine the causal relationship of `self` relative to `other`.
    pub fn compare(&self, other: &Self) -> Result<CausalOrder, VectorClockError> {
        self.check_len(other)?;
        let mut has_less = false;
        let mut has_greater = false;
        for (&a, &b) in self.clocks.iter().zip(other.clocks.iter()) {
            if a < b {
                has_less = true;
            } else if a > b {
                has_greater = true;
            }
        }
        Ok(match (has_less, has_greater) {
            (false, false) => CausalOrder::Equal,
            (true, false) => CausalOrder::Before,
            (false, true) => CausalOrder::After,
            (true, true) => CausalOrder::Concurrent,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guards_reject_invalid_inputs() {
        assert_eq!(LamportVectorClock::new(0), Err(VectorClockError::ZeroNodes));
        let mut c2 = LamportVectorClock::new(2).unwrap();
        assert_eq!(
            c2.tick(2),
            Err(VectorClockError::NodeOutOfBounds { node_id: 2, len: 2 })
        );
        let c3 = LamportVectorClock::new(3).unwrap();
        assert_eq!(
            c2.merge(&c3),
            Err(VectorClockError::LengthMismatch {
                expected: 2,
                actual: 3
            })
        );
        assert_eq!(
            c2.compare(&c3),
            Err(VectorClockError::LengthMismatch {
                expected: 2,
                actual: 3
            })
        );
    }

    #[test]
    fn tick_merge_and_causal_ordering() {
        let mut a = LamportVectorClock::new(2).unwrap();
        let mut b = LamportVectorClock::new(2).unwrap();
        assert_eq!(a.compare(&b), Ok(CausalOrder::Equal));
        assert_eq!(a.tick(0), Ok(1));
        assert_eq!(b.compare(&a), Ok(CausalOrder::Before));
        assert_eq!(a.compare(&b), Ok(CausalOrder::After));
        assert_eq!(b.tick(1), Ok(1));
        assert_eq!(a.compare(&b), Ok(CausalOrder::Concurrent));
        b.merge(&a).unwrap();
        assert_eq!(b.as_slice(), &[1, 1]);
        assert_eq!(a.compare(&b), Ok(CausalOrder::Before));
    }
}
