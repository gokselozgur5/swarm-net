//! Deterministic FNV-1a 64-bit flight-controller parameter-table digest and diff sync.

use std::fmt;

/// A single flight-controller parameter entry.
#[derive(Debug, Clone, PartialEq)]
pub struct ParamEntry {
    pub name: String,
    pub value: f64,
}

/// Key-level diff between two parameter tables.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParamDiff {
    pub added: Vec<String>,
    pub removed: Vec<String>,
    pub changed: Vec<String>,
}

/// Validation errors for parameter table operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParamHashError {
    EmptyName,
    NonFiniteValue(String),
}

impl fmt::Display for ParamHashError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyName => write!(f, "parameter name must not be empty"),
            Self::NonFiniteValue(n) => write!(f, "parameter '{n}' has non-finite value"),
        }
    }
}

impl std::error::Error for ParamHashError {}

/// Validate a slice of parameter entries for non-empty names and finite values.
pub fn validate_params(params: &[ParamEntry]) -> Result<(), ParamHashError> {
    for p in params {
        if p.name.trim().is_empty() {
            return Err(ParamHashError::EmptyName);
        }
        if !p.value.is_finite() {
            return Err(ParamHashError::NonFiniteValue(p.name.clone()));
        }
    }
    Ok(())
}
