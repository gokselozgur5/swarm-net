//! Lightweight deterministic consensus primitives for swarm state agreement.

/// Current outcome of a consensus round.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConsensusState {
    Pending,
    Accepted,
    Rejected,
}

/// A proposal submitted to the swarm for quorum voting.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Proposal {
    pub id: u64,
    pub topic: String,
    pub payload: Vec<u8>,
}

/// A single agent's vote on a proposal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vote {
    pub agent_id: u32,
    pub approve: bool,
}

/// Errors returned by consensus round operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConsensusError {
    ZeroQuorum,
    DuplicateVote,
    RoundClosed,
}

/// Tracks quorum voting for a single proposal.
#[derive(Debug, Clone)]
pub struct ConsensusRound {
    pub proposal: Proposal,
    pub quorum: usize,
    pub total_agents: usize,
    votes: Vec<Vote>,
}

impl ConsensusRound {
    /// Create a new consensus round with a required quorum threshold.
    pub fn new(
        proposal: Proposal,
        quorum: usize,
        total_agents: usize,
    ) -> Result<Self, ConsensusError> {
        if quorum == 0 || quorum > total_agents {
            return Err(ConsensusError::ZeroQuorum);
        }
        Ok(Self {
            proposal,
            quorum,
            total_agents,
            votes: Vec::new(),
        })
    }

    /// Record a unique vote while the round is pending.
    pub fn submit_vote(&mut self, vote: Vote) -> Result<ConsensusState, ConsensusError> {
        if self.votes.iter().any(|v| v.agent_id == vote.agent_id) {
            return Err(ConsensusError::DuplicateVote);
        }
        if self.state() != ConsensusState::Pending {
            return Err(ConsensusError::RoundClosed);
        }
        self.votes.push(vote);
        Ok(self.state())
    }

    /// Compute the current consensus state from recorded votes.
    pub fn state(&self) -> ConsensusState {
        let approvals = self.votes.iter().filter(|v| v.approve).count();
        if approvals >= self.quorum {
            return ConsensusState::Accepted;
        }
        let remaining = self.total_agents.saturating_sub(self.votes.len());
        if approvals + remaining < self.quorum {
            return ConsensusState::Rejected;
        }
        ConsensusState::Pending
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_proposal() -> Proposal {
        Proposal {
            id: 1,
            topic: "swarm/route".into(),
            payload: vec![1, 2, 3],
        }
    }

    #[test]
    fn quorum_accepts_and_rejects_duplicates() {
        let mut round = ConsensusRound::new(sample_proposal(), 2, 3).unwrap();
        assert_eq!(
            round.submit_vote(Vote {
                agent_id: 1,
                approve: true
            }),
            Ok(ConsensusState::Pending)
        );
        assert_eq!(
            round.submit_vote(Vote {
                agent_id: 1,
                approve: true
            }),
            Err(ConsensusError::DuplicateVote)
        );
        assert_eq!(
            round.submit_vote(Vote {
                agent_id: 2,
                approve: true
            }),
            Ok(ConsensusState::Accepted)
        );
    }

    #[test]
    fn impossible_quorum_transitions_to_rejected() {
        let mut round = ConsensusRound::new(sample_proposal(), 2, 3).unwrap();
        assert_eq!(
            round.submit_vote(Vote {
                agent_id: 1,
                approve: false
            }),
            Ok(ConsensusState::Pending)
        );
        assert_eq!(
            round.submit_vote(Vote {
                agent_id: 2,
                approve: false
            }),
            Ok(ConsensusState::Rejected)
        );
    }

    #[test]
    fn decided_rounds_refuse_late_votes() {
        for (approve, outcome) in [
            (false, ConsensusState::Rejected),
            (true, ConsensusState::Accepted),
        ] {
            let mut round = ConsensusRound::new(sample_proposal(), 2, 3).unwrap();
            for agent_id in [1, 2] {
                round.submit_vote(Vote { agent_id, approve }).unwrap();
            }
            assert_eq!(round.state(), outcome);
            for agent_id in [3, 4] {
                assert!(round
                    .submit_vote(Vote {
                        agent_id,
                        approve: !approve
                    })
                    .is_err());
            }
            assert_eq!(round.votes.len(), 2);
            assert_eq!(round.state(), outcome);
        }
    }

    #[test]
    fn invalid_quorum_returns_error() {
        assert_eq!(
            ConsensusRound::new(sample_proposal(), 0, 3).unwrap_err(),
            ConsensusError::ZeroQuorum
        );
        assert_eq!(
            ConsensusRound::new(sample_proposal(), 4, 3).unwrap_err(),
            ConsensusError::ZeroQuorum
        );
    }
}
