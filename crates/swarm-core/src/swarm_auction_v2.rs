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
