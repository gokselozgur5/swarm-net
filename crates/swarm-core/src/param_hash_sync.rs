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

const FNV_OFFSET_BASIS: u64 = 0xcbf29ce484222325;
const FNV_PRIME: u64 = 0x100000001b3;

fn fnv1a_update(mut hash: u64, bytes: &[u8]) -> u64 {
    for &b in bytes {
        hash ^= u64::from(b);
        hash = hash.wrapping_mul(FNV_PRIME);
    }
    hash
}

/// Compute a deterministic FNV-1a 64-bit digest over a sorted parameter table.
pub fn compute_param_table_hash(params: &[ParamEntry]) -> Result<u64, ParamHashError> {
    validate_params(params)?;
    let mut sorted: Vec<&ParamEntry> = params.iter().collect();
    sorted.sort_by(|a, b| a.name.cmp(&b.name));
    let mut hash = FNV_OFFSET_BASIS;
    for p in sorted {
        let val = if p.value == 0.0 { 0.0 } else { p.value };
        hash = fnv1a_update(hash, p.name.as_bytes());
        hash = fnv1a_update(hash, &[0]);
        hash = fnv1a_update(hash, &val.to_le_bytes());
    }
    Ok(hash)
}

/// Compute sorted added, removed, and changed parameter names between two tables.
pub fn diff_param_tables(
    local: &[ParamEntry],
    remote: &[ParamEntry],
) -> Result<ParamDiff, ParamHashError> {
    validate_params(local)?;
    validate_params(remote)?;
    let local_map: std::collections::BTreeMap<&str, f64> =
        local.iter().map(|p| (p.name.as_str(), p.value)).collect();
    let remote_map: std::collections::BTreeMap<&str, f64> =
        remote.iter().map(|p| (p.name.as_str(), p.value)).collect();
    let added = remote_map
        .keys()
        .filter(|k| !local_map.contains_key(*k))
        .map(|k| (*k).to_string())
        .collect();
    let removed = local_map
        .keys()
        .filter(|k| !remote_map.contains_key(*k))
        .map(|k| (*k).to_string())
        .collect();
    let changed = local_map
        .iter()
        .filter_map(|(k, lv)| {
            remote_map
                .get(k)
                .filter(|rv| (*rv - *lv).abs() > f64::EPSILON)
                .map(|_| (*k).to_string())
        })
        .collect();
    Ok(ParamDiff { added, removed, changed })
}
