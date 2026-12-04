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
    pub fn new(proposal: Proposal, quorum: usize, total_agents: usize) -> Result<Self, ConsensusError> {
        if quorum == 0 || quorum > total_agents {
            return Err(ConsensusError::ZeroQuorum);
        }
        Ok(Self { proposal, quorum, total_agents, votes: Vec::new() })
    }

    /// Record an agent's vote, rejecting duplicate votes from the same agent.
    pub fn submit_vote(&mut self, vote: Vote) -> Result<ConsensusState, ConsensusError> {
        if self.votes.iter().any(|v| v.agent_id == vote.agent_id) {
            return Err(ConsensusError::DuplicateVote);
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
