//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::Bench;
use kn_stress::Kind;

use crate::sim::KEYS;

/// Every bench, a scene each.
#[must_use]
pub fn benches() -> Vec<Bench> {
    KEYS.iter().zip(Kind::ALL).map(|(key, kind)| Bench::new(kind.name(), &[&format!("{key:?}")])).collect()
}
