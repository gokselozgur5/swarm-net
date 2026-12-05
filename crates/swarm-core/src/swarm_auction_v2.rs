//! Multi-item combinatorial task bundle auction with battery-aware costing.

/// Errors returned by combinatorial auction configuration and solving.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuctionError {
    InvalidConfig,
    InvalidInput,
    DuplicateId,
    InfeasibleBundle,
}

/// Costing and constraint configuration for combinatorial bundle auctions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AuctionConfig {
    pub travel_cost_per_meter: f64,
    pub battery_penalty_weight: f64,
    pub min_battery_pct: f64,
    pub low_battery_threshold_pct: f64,
    pub max_bundle_size: usize,
}

impl Default for AuctionConfig {
    fn default() -> Self {
        Self {
            travel_cost_per_meter: 0.05,
            battery_penalty_weight: 25.0,
            min_battery_pct: 15.0,
            low_battery_threshold_pct: 35.0,
            max_bundle_size: 4,
        }
    }
}

/// Agent state and energy parameters participating in bundle auctions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AuctionAgent {
    pub id: u32,
    pub position: [f64; 3],
    pub battery_pct: f64,
    pub energy_per_meter_pct: f64,
    pub max_bundle_size: usize,
}

/// Task item eligible for combinatorial bundle allocation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AuctionTask {
    pub id: u32,
    pub position: [f64; 3],
    pub reward: f64,
    pub energy_cost_pct: f64,
    pub conflict_group: Option<u32>,
}

/// Cost and net utility breakdown for an evaluated agent task bundle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BundleEvaluation {
    pub total_distance_m: f64,
    pub travel_cost: f64,
    pub energy_used_pct: f64,
    pub remaining_battery_pct: f64,
    pub battery_penalty: f64,
    pub gross_reward: f64,
    pub net_value: f64,
}

/// Candidate combinatorial bid offered by an agent for an ordered task bundle.
#[derive(Debug, Clone, PartialEq)]
pub struct BundleBid {
    pub agent_id: u32,
    pub task_ids: Vec<u32>,
    pub travel_cost: f64,
    pub battery_penalty: f64,
    pub gross_reward: f64,
    pub net_value: f64,
    pub remaining_battery_pct: f64,
}

/// Final conflict-free assignment outcome of a combinatorial auction round.
#[derive(Debug, Clone, PartialEq)]
pub struct AuctionOutcome {
    pub winners: Vec<BundleBid>,
    pub unassigned_tasks: Vec<u32>,
    pub total_net_value: f64,
    pub total_travel_cost: f64,
    pub total_battery_penalty: f64,
}

fn is_finite_pos(pos: [f64; 3]) -> bool {
    pos.iter().all(|v| v.is_finite())
}

impl AuctionConfig {
    /// Validates non-negative weights, bounded reserve thresholds, and bundle cap.
    pub fn validate(&self) -> Result<(), AuctionError> {
        let valid_weights = self.travel_cost_per_meter.is_finite()
            && self.travel_cost_per_meter >= 0.0
            && self.battery_penalty_weight.is_finite()
            && self.battery_penalty_weight >= 0.0;
        let valid_battery = self.min_battery_pct.is_finite()
            && self.low_battery_threshold_pct.is_finite()
            && (0.0..=100.0).contains(&self.min_battery_pct)
            && self.low_battery_threshold_pct >= self.min_battery_pct
            && self.low_battery_threshold_pct <= 100.0;
        if !valid_weights || !valid_battery || self.max_bundle_size == 0 {
            return Err(AuctionError::InvalidConfig);
        }
        Ok(())
    }
}

impl AuctionAgent {
    /// Validates finite coordinates, battery range, energy rate, and bundle limit.
    pub fn validate(&self) -> Result<(), AuctionError> {
        let valid = is_finite_pos(self.position)
            && self.battery_pct.is_finite()
            && (0.0..=100.0).contains(&self.battery_pct)
            && self.energy_per_meter_pct.is_finite()
            && self.energy_per_meter_pct >= 0.0
            && self.max_bundle_size > 0;
        if !valid {
            return Err(AuctionError::InvalidInput);
        }
        Ok(())
    }
}
